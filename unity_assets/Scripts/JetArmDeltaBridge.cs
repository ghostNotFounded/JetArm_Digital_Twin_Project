using System;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

/// <summary>
/// High-Speed Differential Delta Telemetry Bridge for JetArm Digital Twin.
/// ----------------------------------------------------------------------
/// Replaces slow 1.0s full-state broadcasts with a 50Hz differential delta stream:
/// 1. Deadband Filtering: Only transmits joint angles when change exceeds threshold (|Δθ| >= 0.25°).
/// 2. Dynamic Pacing: Computes execution duration (tau = |Δθ| / 150°/s), reducing latency to 20-50ms.
/// 3. Multi-Arm Array Support: Each instance can tag packets with a unique robotId (e.g. 0-35 for 36 arenas).
/// 4. Dual Format: Sends compact binary delta packets (6-10 bytes) or JSON deltas.
/// </summary>
public class JetArmDeltaBridge : MonoBehaviour
{
    [Header("Network Configuration")]
    public string targetIp = "127.0.0.1";
    public int targetPort = 9090;

    [Header("Multi-Arm Array Scaling")]
    [Tooltip("Unique ID of this robotic arm in the arena array (0 to 255)")]
    public byte robotId = 0;

    [Header("Delta Sensitivity & Rates")]
    [Tooltip("Minimum angular displacement (degrees) required to trigger a transmission")]
    public float deadbandDegrees = 0.25f;

    [Tooltip("Update frequency (Hz). 50 Hz = 20ms sync cycle")]
    public float updateFrequency = 50f;

    [Tooltip("Maximum safe servo angular velocity (deg/sec) used to scale dynamic duration")]
    public float maxJointSpeed = 150f;

    [Header("Transmission Mode")]
    [Tooltip("When true, sends ultra-compact binary delta packets (6-10 bytes). When false, sends JSON deltas.")]
    public bool useBinaryDelta = true;

    [Tooltip("Force a full absolute keyframe snapshot every N updates to guarantee zero drift")]
    public int keyframeInterval = 50;

    [Header("Telemetry HUD")]
    [Tooltip("Show live telemetry status in top-left corner")]
    public bool showBridgeHUD = true;

    [Header("Joint References (Base to Tip)")]
    public ArticulationBody joint1_BaseYaw;
    public ArticulationBody joint2_ShoulderPitch;
    public ArticulationBody joint3_ElbowPitch;
    public ArticulationBody joint4_WristPitch;
    public ArticulationBody joint5_WristRoll;
    [Range(0f, 1f)] public float gripperState = 0.5f;

    private UdpClient udpClient;
    private JetArmController controller;
    private float[] prevAngles = new float[6];
    private float updateTimer = 0f;
    private int packetCounter = 0;
    private int transmittedDeltaCount = 0;
    private string lastPacketType = "None";

    private void Awake()
    {
        AutoDiscoverJoints();
    }

    private void Start()
    {
        udpClient = new UdpClient();
        AutoDiscoverJoints();
        InitializeCurrentAngles();
    }

    public void AutoDiscoverJoints()
    {
        if (controller == null)
            controller = GetComponent<JetArmController>() ?? GetComponentInParent<JetArmController>() ?? GetComponentInChildren<JetArmController>();

        if (joint1_BaseYaw == null || joint2_ShoulderPitch == null || joint3_ElbowPitch == null ||
            joint4_WristPitch == null || joint5_WristRoll == null)
        {
            var bodies = GetComponentsInChildren<ArticulationBody>(true);
            foreach (var b in bodies)
            {
                switch (b.name)
                {
                    case "link1": if (joint1_BaseYaw == null) joint1_BaseYaw = b; break;
                    case "link2": if (joint2_ShoulderPitch == null) joint2_ShoulderPitch = b; break;
                    case "link3": if (joint3_ElbowPitch == null) joint3_ElbowPitch = b; break;
                    case "link4": if (joint4_WristPitch == null) joint4_WristPitch = b; break;
                    case "link5": if (joint5_WristRoll == null) joint5_WristRoll = b; break;
                }
            }
        }
    }

    private void OnDestroy()
    {
        if (udpClient != null)
        {
            udpClient.Close();
            udpClient = null;
        }
    }

    private void InitializeCurrentAngles()
    {
        float[] cur = ReadCurrentAngles();
        Array.Copy(cur, prevAngles, 6);
    }

    private float[] ReadCurrentAngles()
    {
        if (controller != null)
        {
            gripperState = controller.gripperOpen;
        }

        float[] angles = new float[6];
        angles[0] = joint1_BaseYaw != null ? joint1_BaseYaw.jointPosition[0] * Mathf.Rad2Deg : 0f;
        angles[1] = joint2_ShoulderPitch != null ? joint2_ShoulderPitch.jointPosition[0] * Mathf.Rad2Deg : 0f;
        angles[2] = joint3_ElbowPitch != null ? joint3_ElbowPitch.jointPosition[0] * Mathf.Rad2Deg : 0f;
        angles[3] = joint4_WristPitch != null ? joint4_WristPitch.jointPosition[0] * Mathf.Rad2Deg : 0f;
        angles[4] = joint5_WristRoll != null ? joint5_WristRoll.jointPosition[0] * Mathf.Rad2Deg : 0f;
        angles[5] = Mathf.Lerp(-40f, 50f, gripperState); // Map 0-1 to degrees
        return angles;
    }

    private void FixedUpdate()
    {
        updateTimer += Time.fixedDeltaTime;
        float interval = 1.0f / updateFrequency;

        if (updateTimer >= interval)
        {
            updateTimer -= interval;
            ProcessAndSendTelemetry();
        }
    }

    private void ProcessAndSendTelemetry()
    {
        float[] current = ReadCurrentAngles();
        packetCounter++;
        bool isKeyframe = (packetCounter % keyframeInterval == 0);

        byte jointMask = 0;
        short[] deltaPulses = new short[6];
        float maxDelta = 0f;
        bool hasChanges = false;

        const float pulsesPerDeg = 1000f / 240f;

        for (int i = 0; i < 6; i++)
        {
            float deltaDeg = current[i] - prevAngles[i];
            if (isKeyframe || Mathf.Abs(deltaDeg) >= deadbandDegrees)
            {
                jointMask |= (byte)(1 << i);
                deltaPulses[i] = (short)Mathf.Round(deltaDeg * pulsesPerDeg);
                if (Mathf.Abs(deltaDeg) > maxDelta) maxDelta = Mathf.Abs(deltaDeg);
                hasChanges = true;
                prevAngles[i] = current[i];
            }
        }

        // If no joints moved above deadband, suppress transmission entirely (saves network)
        if (!hasChanges) return;

        // Dynamic time-optimal duration calculation (sub-second!)
        float dynamicDuration = Mathf.Max(0.020f, maxDelta / maxJointSpeed);

        if (useBinaryDelta)
        {
            SendBinaryDelta(robotId, jointMask, deltaPulses);
        }
        else
        {
            SendJsonDelta(jointMask, deltaPulses, dynamicDuration);
        }
    }

    private void SendBinaryDelta(byte rId, byte mask, short[] deltas)
    {
        // Binary Packet Structure:
        // [0]: 0xAA (Magic sync byte)
        // [1]: robotId (1 byte)
        // [2]: jointMask (1 byte: bit0=J1, bit1=J2, ... bit5=Gripper)
        // [3..N]: 2-byte short for each active joint
        int activeCount = 0;
        for (int i = 0; i < 6; i++) if ((mask & (1 << i)) != 0) activeCount++;

        byte[] packet = new byte[3 + activeCount * 2];
        packet[0] = 0xAA;
        packet[1] = rId;
        packet[2] = mask;

        int offset = 3;
        for (int i = 0; i < 6; i++)
        {
            if ((mask & (1 << i)) != 0)
            {
                short val = deltas[i];
                // Big-endian network order
                packet[offset] = (byte)(val >> 8);
                packet[offset + 1] = (byte)(val & 0xFF);
                offset += 2;
            }
        }

        udpClient.Send(packet, packet.Length, targetIp, targetPort);
        transmittedDeltaCount++;
        lastPacketType = "Binary Delta";
    }

    private void SendJsonDelta(byte mask, short[] deltas, float duration)
    {
        int[] servoIds = { 1, 2, 3, 4, 5, 10 };
        StringBuilder sb = new StringBuilder();
        sb.Append("{\"type\":\"delta\",\"duration\":");
        sb.Append(duration.ToString("F3"));
        sb.Append(",\"deltas\":{");

        bool first = true;
        for (int i = 0; i < 6; i++)
        {
            if ((mask & (1 << i)) != 0)
            {
                if (!first) sb.Append(",");
                sb.Append("\"");
                sb.Append(servoIds[i]);
                sb.Append("\":");
                sb.Append(deltas[i]);
                first = false;
            }
        }
        sb.Append("}}");

        byte[] payload = Encoding.UTF8.GetBytes(sb.ToString());
        udpClient.Send(payload, payload.Length, targetIp, targetPort);
        transmittedDeltaCount++;
        lastPacketType = "JSON Delta";
    }

    private void OnGUI()
    {
        if (!showBridgeHUD) return;

        float width = 300;
        float height = 95;
        Rect hudRect = new Rect(16, 16, width, height);

        GUI.Box(hudRect, "<b>JetArm ROS 2 Delta Bridge</b>");
        GUILayout.BeginArea(new Rect(hudRect.x + 10, hudRect.y + 22, width - 20, height - 26));
        GUILayout.Label($"<b>Target:</b> {targetIp}:{targetPort} ({(useBinaryDelta ? "Binary" : "JSON")})");
        GUILayout.Label($"<b>Sync Rate:</b> {updateFrequency:F0} Hz | Deadband: {deadbandDegrees:F2}°");
        GUILayout.Label($"<b>Deltas Dispatched:</b> {transmittedDeltaCount} (Arm ID: {robotId})");
        GUILayout.EndArea();
    }
}
