using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using UnityEngine;

/// <summary>
/// High-Speed Real-Time 3D Scanning & Point Cloud Renderer for Unity.
/// =================================================================
/// Connects to fast_scan_bridge.py (Port 9091) to stream Gazebo/Orbbec 3D scans
/// at 30-50 FPS with sub-20ms latency.
/// 
/// Replaces slow 5-second disk/Blender workflows with direct GPU vertex rendering.
/// </summary>
[RequireComponent(typeof(MeshFilter), typeof(MeshRenderer))]
public class FastPointCloudRenderer : MonoBehaviour
{
    [Header("Network Configuration")]
    [Tooltip("UDP listen port matching fast_scan_bridge.py")]
    public int listenPort = 9091;

    [Header("Point Cloud Visualization")]
    public bool renderPointCloud = true;
    [Range(0.002f, 0.05f)] public float pointDisplaySize = 0.008f;
    public Color defaultTint = Color.white;
    [Tooltip("Optional override; defaults to Resources/PointCloud.shader")]
    public Shader pointShader;

    [Header("Coordinate Calibration & Transform")]
    [Tooltip("Offset relative to this GameObject. Points are in base_link, so parent this object to the robot's base_link with an identity transform.")]
    public Vector3 scanOffset = new Vector3(0f, 0f, 0f);
    public Vector3 scanEulerRotation = new Vector3(0f, 0f, 0f);
    public float scaleFactor = 1.0f;

    [Header("Performance Stats (Live)")]
    public int totalPointsRendered = 0;
    public float streamFPS = 0f;
    public float streamLatencyMs = 0f;

    [Header("HUD Display")]
    public bool showScanHUD = true;

    // UDP & Threading
    private const int HeaderSize = 10;
    private UdpClient udpClient;
    private Thread receiveThread;
    private volatile bool isRunning = false;

    // UnityEngine.Time is main-thread only; the receive thread uses this instead
    private static readonly System.Diagnostics.Stopwatch Clock = System.Diagnostics.Stopwatch.StartNew();

    // Reassembly buffer: FrameID -> (TotalChunks, Dictionary<ChunkIdx, (Vector3[], Color32[])>)
    private class FrameReassembly
    {
        public int TotalChunks;
        public Dictionary<int, Tuple<Vector3[], Color32[]>> Chunks = new Dictionary<int, Tuple<Vector3[], Color32[]>>();
        public float Timestamp;
    }
    private const float FrameTimeoutSeconds = 0.25f;
    private readonly List<ushort> staleKeys = new List<ushort>();
    private readonly Dictionary<ushort, FrameReassembly> frameBuffers = new Dictionary<ushort, FrameReassembly>();

    // Completed Frames Queue (Thread-Safe)
    private readonly ConcurrentQueue<Tuple<Vector3[], Color32[]>> completedFrames = new ConcurrentQueue<Tuple<Vector3[], Color32[]>>();

    // Unity Mesh
    private Mesh pointMesh;
    private MeshFilter meshFilter;
    private MeshRenderer meshRenderer;
    private Material pointMaterial;
    private Vector3[] quadVertices = new Vector3[0];
    private Color32[] quadColors = new Color32[0];
    private Vector2[] quadCorners = new Vector2[0];
    private int[] quadIndices = new int[0];

    private bool hasStream = false;
    private float lastFrameTime = 0f;
    private float lastFrameInterval = 0f;

    private int frameCounter = 0;
    private float fpsTimer = 0f;

    private void Awake()
    {
        meshFilter = GetComponent<MeshFilter>();
        meshRenderer = GetComponent<MeshRenderer>();

        pointMesh = new Mesh();
        pointMesh.name = "Dynamic_PointCloud_Mesh";
        pointMesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        meshFilter.mesh = pointMesh;

        InitializePointMaterial();
    }

    private void Start()
    {
        StartUdpReceiver();
    }

    private void OnDestroy()
    {
        StopUdpReceiver();
        if (pointMaterial != null) Destroy(pointMaterial);
        if (pointMesh != null) Destroy(pointMesh);
    }

    private void InitializePointMaterial()
    {
        // Lives in a Resources folder, so builds always include it
        if (pointShader == null) pointShader = Resources.Load<Shader>("PointCloud");
        if (pointShader == null)
        {
            Debug.LogError("[FastScan] PointCloud.shader is missing from Assets/Resources; the scan cannot be drawn.");
            return;
        }

        pointMaterial = new Material(pointShader);
        pointMaterial.name = "FastScan_Point_Material";
        meshRenderer.sharedMaterial = pointMaterial;
    }

    private void StartUdpReceiver()
    {
        try
        {
            udpClient = new UdpClient(listenPort);
            udpClient.Client.ReceiveBufferSize = 4 * 1024 * 1024;  // Linux caps this at net.core.rmem_max
            isRunning = true;
            receiveThread = new Thread(ReceiveThreadLoop) { IsBackground = true, Priority = System.Threading.ThreadPriority.AboveNormal };
            receiveThread.Start();
            Debug.Log($"<color=#4cd137>[FastScan]</color> UDP Stream Receiver listening on port {listenPort}");
        }
        catch (Exception ex)
        {
            Debug.LogError($"[FastScan] Failed to bind UDP port {listenPort}: {ex.Message}");
        }
    }

    private void StopUdpReceiver()
    {
        isRunning = false;
        if (udpClient != null)
        {
            udpClient.Close();
            udpClient = null;
        }
        if (receiveThread != null)
        {
            // Closing the socket unblocks Receive(), so the loop exits by itself
            receiveThread.Join(500);
            receiveThread = null;
        }
    }

    private void ReceiveThreadLoop()
    {
        IPEndPoint remoteEP = new IPEndPoint(IPAddress.Any, 0);

        UdpClient client = udpClient;

        while (isRunning)
        {
            try
            {
                byte[] packet = client.Receive(ref remoteEP);
                ProcessIncomingPacket(packet);
            }
            catch (SocketException)
            {
                break;
            }
            catch (Exception ex)
            {
                if (isRunning) Debug.LogWarning($"[FastScan] Receiver error: {ex.Message}");
            }
        }
    }

    private void ProcessIncomingPacket(byte[] packet)
    {
        if (packet.Length < HeaderSize) return;

        // Check Magic Sync: 0xBB 0x5D
        if (packet[0] != 0xBB || packet[1] != 0x5D) return;

        ushort frameId = (ushort)((packet[2] << 8) | packet[3]);
        int chunkIdx = (packet[4] << 8) | packet[5];
        int totalChunks = (packet[6] << 8) | packet[7];
        int pointCount = (packet[8] << 8) | packet[9];
        if (chunkIdx >= totalChunks) return;

        if (packet.Length < HeaderSize + pointCount * 9) return;

        Vector3[] chunkPts = new Vector3[pointCount];
        Color32[] chunkCols = new Color32[pointCount];

        const float invScale = 1.0f / 10000.0f; // Scale 0.1mm back to meters
        int offset = HeaderSize;

        for (int i = 0; i < pointCount; i++)
        {
            short rawX = (short)((packet[offset] << 8) | packet[offset + 1]);
            short rawY = (short)((packet[offset + 2] << 8) | packet[offset + 3]);
            short rawZ = (short)((packet[offset + 4] << 8) | packet[offset + 5]);
            byte r = packet[offset + 6];
            byte g = packet[offset + 7];
            byte b = packet[offset + 8];
            offset += 9;

            // Points arrive in the robot base frame (ROS: X forward, Y left, Z up).
            // Map to Unity (X right, Y up, Z forward).
            float x = -rawY * invScale;
            float y = rawZ * invScale;
            float z = rawX * invScale;

            chunkPts[i] = new Vector3(x, y, z);
            chunkCols[i] = new Color32(r, g, b, 255);
        }

        lock (frameBuffers)
        {
            float now = (float)Clock.Elapsed.TotalSeconds;

            // Drop frames that can no longer complete (a chunk was lost)
            staleKeys.Clear();
            foreach (var kvp in frameBuffers)
            {
                if (now - kvp.Value.Timestamp > FrameTimeoutSeconds) staleKeys.Add(kvp.Key);
            }
            foreach (var k in staleKeys) frameBuffers.Remove(k);

            // A different chunk count means the id was reused by another frame
            if (!frameBuffers.TryGetValue(frameId, out FrameReassembly frame) || frame.TotalChunks != totalChunks)
            {
                frame = new FrameReassembly { TotalChunks = totalChunks, Timestamp = now };
                frameBuffers[frameId] = frame;
            }

            frame.Chunks[chunkIdx] = new Tuple<Vector3[], Color32[]>(chunkPts, chunkCols);

            // If all chunks received, assemble full frame!
            if (frame.Chunks.Count >= frame.TotalChunks)
            {
                AssembleAndEnqueueFrame(frame);
                frameBuffers.Remove(frameId);
            }
        }
    }

    private void AssembleAndEnqueueFrame(FrameReassembly frame)
    {
        int total = 0;
        foreach (var chunk in frame.Chunks.Values) total += chunk.Item1.Length;

        Vector3[] allPts = new Vector3[total];
        Color32[] allCols = new Color32[total];

        int destIndex = 0;
        for (int i = 0; i < frame.TotalChunks; i++)
        {
            if (frame.Chunks.TryGetValue(i, out var chunkData))
            {
                Array.Copy(chunkData.Item1, 0, allPts, destIndex, chunkData.Item1.Length);
                Array.Copy(chunkData.Item2, 0, allCols, destIndex, chunkData.Item2.Length);
                destIndex += chunkData.Item1.Length;
            }
        }

        // Update() draws only the newest; bound the queue in case it is not running
        while (completedFrames.Count > 1) completedFrames.TryDequeue(out _);
        completedFrames.Enqueue(new Tuple<Vector3[], Color32[]>(allPts, allCols));
    }

    private void Update()
    {
        fpsTimer += Time.deltaTime;
        if (fpsTimer >= 1.0f)
        {
            streamFPS = frameCounter / fpsTimer;
            frameCounter = 0;
            fpsTimer = 0f;
        }

        if (pointMaterial != null)
        {
            pointMaterial.SetFloat("_PointSize", pointDisplaySize);
            pointMaterial.SetColor("_Tint", defaultTint);
        }

        // Drain the queue so only the newest scan is drawn, and none is left over while hidden
        Tuple<Vector3[], Color32[]> latest = null;
        while (completedFrames.TryDequeue(out var frameData)) latest = frameData;

        float now = Time.realtimeSinceStartup;
        if (latest != null)
        {
            lastFrameInterval = hasStream ? now - lastFrameTime : 0f;
            lastFrameTime = now;
            hasStream = true;
        }
        else if (hasStream && now - lastFrameTime > Mathf.Max(1f, 3f * Mathf.Min(lastFrameInterval, 10f)))
        {
            // The stream stopped: do not present its last scan as live
            hasStream = false;
            ClearPoints();
        }

        if (!renderPointCloud)
        {
            if (pointMesh.vertexCount > 0) pointMesh.Clear();
            return;
        }

        // Apply any newly completed scan frame
        if (latest != null)
        {
            ApplyPointCloudMesh(latest.Item1, latest.Item2);
            frameCounter++;
        }
    }

    private void ApplyPointCloudMesh(Vector3[] points, Color32[] colors)
    {
        if (points.Length == 0)
        {
            ClearPoints();
            return;
        }
        totalPointsRendered = points.Length;

        // Apply transform calibration
        Quaternion rot = Quaternion.Euler(scanEulerRotation);
        for (int i = 0; i < points.Length; i++)
        {
            points[i] = (rot * points[i]) * scaleFactor + scanOffset;
        }

        // Four vertices per point, expanded to a camera-facing square by the shader
        int vertexCount = totalPointsRendered * 4;
        EnsureQuadCapacity(totalPointsRendered);
        for (int i = 0; i < totalPointsRendered; i++)
        {
            int v = i * 4;
            quadVertices[v] = quadVertices[v + 1] = quadVertices[v + 2] = quadVertices[v + 3] = points[i];
            quadColors[v] = quadColors[v + 1] = quadColors[v + 2] = quadColors[v + 3] = colors[i];
        }

        pointMesh.Clear();
        pointMesh.SetVertices(quadVertices, 0, vertexCount);
        pointMesh.SetColors(quadColors, 0, vertexCount);
        pointMesh.SetUVs(0, quadCorners, 0, vertexCount);
        pointMesh.SetIndices(quadIndices, 0, vertexCount, MeshTopology.Quads, 0, false);
        pointMesh.RecalculateBounds();
    }

    private void ClearPoints()
    {
        pointMesh.Clear();
        totalPointsRendered = 0;
    }

    private void EnsureQuadCapacity(int pointCount)
    {
        if (quadVertices.Length >= pointCount * 4) return;

        int capacity = Mathf.NextPowerOfTwo(pointCount) * 4;
        quadVertices = new Vector3[capacity];
        quadColors = new Color32[capacity];
        quadCorners = new Vector2[capacity];
        quadIndices = new int[capacity];
        for (int v = 0; v < capacity; v += 4)
        {
            quadCorners[v] = new Vector2(-1f, -1f);
            quadCorners[v + 1] = new Vector2(-1f, 1f);
            quadCorners[v + 2] = new Vector2(1f, 1f);
            quadCorners[v + 3] = new Vector2(1f, -1f);
            for (int k = 0; k < 4; k++) quadIndices[v + k] = v + k;
        }
    }

    private void OnGUI()
    {
        if (!showScanHUD) return;

        float width = 300;
        float height = 110;
        Rect hudRect = new Rect(16, 120, width, height);

        GUI.Box(hudRect, "<b>Live 3D Scan Streamer (Gazebo / Orbbec)</b>");
        GUILayout.BeginArea(new Rect(hudRect.x + 10, hudRect.y + 24, width - 20, height - 28));

        GUILayout.Label($"<b>Status:</b> {(hasStream ? "<color=#4cd137>Streaming Active</color>" : "<color=#fbc531>Waiting for UDP 9091</color>")}");
        GUILayout.Label($"<b>Points:</b> {totalPointsRendered:N0} | <b>Stream Rate:</b> {streamFPS:F1} FPS");

        GUILayout.BeginHorizontal();
        renderPointCloud = GUILayout.Toggle(renderPointCloud, " Render Points");
        if (GUILayout.Button("Reset Mesh", GUILayout.Width(90)))
        {
            ClearPoints();
        }
        GUILayout.EndHorizontal();

        GUILayout.EndArea();
    }
}
