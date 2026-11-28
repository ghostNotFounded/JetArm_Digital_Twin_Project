using System;
using UnityEngine;

/// <summary>
/// Precision Fingertip Tracker for JetArm 6DOF gripper.
/// - Identifies and tracks both left (l_out_link) and right (r_out_link) outer fingertips.
/// - Calculates world positions, tip orientations, and grasp midpoint.
/// - Displays ONLY the central pointing vector originating from the grasp midpoint
///   and the origin point sphere itself.
/// - Works in both Edit Mode ([ExecuteAlways]) and Play Mode.
/// </summary>
[ExecuteAlways]
public class FingertipTracker : MonoBehaviour
{
    [Header("Fingertip Links")]
    [Tooltip("Left outer finger link (l_out_link)")]
    public Transform leftFingerLink;

    [Tooltip("Right outer finger link (r_out_link)")]
    public Transform rightFingerLink;

    [Header("Tip Offsets & Dimensions")]
    [Tooltip("Local offset from link origin to the contact tip.")]
    public Vector3 localTipOffset = new Vector3(0.006f, 0.038f, 0f);

    [Tooltip("Length of the visual pointing vector (meters).")]
    [Range(0.02f, 0.4f)]
    public float vectorLength = 0.12f;

    [Tooltip("Shaft thickness of the visual pointing vector (meters).")]
    [Range(0.001f, 0.01f)]
    public float shaftRadius = 0.0025f;

    [Tooltip("Radius of the origin point sphere (meters).")]
    [Range(0.002f, 0.015f)]
    public float originPointRadius = 0.005f;

    [Header("Visual Colors")]
    public Color vectorColor = new Color(0f, 0.9f, 1f, 1f);        // Electric Cyan
    public Color originPointColor = new Color(1f, 0.85f, 0.1f, 1f); // Vibrant Gold/Yellow

    [Header("Display Toggles")]
    public bool show3DVisuals = true;
    public bool showSceneGizmos = true;

    [Header("Real-time Tracking Data")]
    [SerializeField] private Vector3 leftTipPosition;
    [SerializeField] private Vector3 rightTipPosition;
    [SerializeField] private Vector3 graspMidpoint;
    [SerializeField] private Vector3 leftPointingVector;
    [SerializeField] private Vector3 rightPointingVector;
    [SerializeField] private Vector3 centerPointingVector;
    [SerializeField] private float fingertipDistance;

    // Public properties
    public Vector3 LeftTipPosition => leftTipPosition;
    public Vector3 RightTipPosition => rightTipPosition;
    public Vector3 GraspMidpoint => graspMidpoint;
    public Vector3 LeftPointingVector => leftPointingVector;
    public Vector3 RightPointingVector => rightPointingVector;
    public Vector3 CenterPointingVector => centerPointingVector;
    public float FingertipDistance => fingertipDistance;

    // 3D Visual Objects (Only origin point + central vector)
    private GameObject visualsRoot;
    private GameObject originPointObj;
    private GameObject centerShaft;
    private GameObject centerHead;

    private Material vectorMat;
    private Material originMat;

    private void OnEnable()
    {
        InitializeTracker();
    }

    private void Start()
    {
        InitializeTracker();
    }

    private void OnDisable()
    {
        CleanupVisuals();
    }

    public void InitializeTracker()
    {
        FindFingerLinks();
        UpdateTrackingMath();
        Build3DVisuals();
        UpdateAllVisuals();
    }

    public void FindFingerLinks()
    {
        if (leftFingerLink != null && rightFingerLink != null) return;

        var allTransforms = GetComponentsInChildren<Transform>(true);
        foreach (var t in allTransforms)
        {
            if (leftFingerLink == null && t.name == "l_out_link") leftFingerLink = t;
            if (rightFingerLink == null && t.name == "r_out_link") rightFingerLink = t;
        }
    }

    public void UpdateTrackingMath()
    {
        if (leftFingerLink == null || rightFingerLink == null) return;

        leftTipPosition = leftFingerLink.TransformPoint(localTipOffset);
        rightTipPosition = rightFingerLink.TransformPoint(localTipOffset);

        graspMidpoint = (leftTipPosition + rightTipPosition) * 0.5f;
        fingertipDistance = Vector3.Distance(leftTipPosition, rightTipPosition);

        // Pointing directions along the fingers' longitudinal axis
        leftPointingVector = leftFingerLink.TransformDirection(Vector3.up).normalized;
        rightPointingVector = rightFingerLink.TransformDirection(Vector3.up).normalized;
        centerPointingVector = ((leftPointingVector + rightPointingVector) * 0.5f).normalized;
    }

    private void Update()
    {
        if (leftFingerLink == null || rightFingerLink == null)
        {
            FindFingerLinks();
            if (leftFingerLink == null || rightFingerLink == null) return;
        }

        UpdateTrackingMath();
        UpdateAllVisuals();
    }

    private void Build3DVisuals()
    {
        CleanupVisuals();

        visualsRoot = new GameObject("_FingertipCentralVisuals");
        visualsRoot.transform.SetParent(transform, false);
        visualsRoot.hideFlags = HideFlags.DontSave;

        vectorMat = CreateEmissiveMaterial(vectorColor);
        originMat = CreateEmissiveMaterial(originPointColor);

        // 1. Origin Point Sphere (Where the central vector originates)
        originPointObj = CreatePrimitive(PrimitiveType.Sphere, "GraspOriginPoint", originMat);

        // 2. Central Vector (Shaft Cylinder + Arrow Tip Sphere)
        centerShaft = CreatePrimitive(PrimitiveType.Cylinder, "CentralVectorShaft", vectorMat);
        centerHead = CreatePrimitive(PrimitiveType.Sphere, "CentralVectorTip", vectorMat);
    }

    private GameObject CreatePrimitive(PrimitiveType type, string name, Material mat)
    {
        GameObject go = GameObject.CreatePrimitive(type);
        go.name = name;
        go.transform.SetParent(visualsRoot.transform, false);
        go.hideFlags = HideFlags.DontSave;

        var col = go.GetComponent<Collider>();
        if (col != null) DestroyImmediate(col);

        var mr = go.GetComponent<MeshRenderer>();
        if (mr != null)
        {
            mr.material = mat;
            mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            mr.receiveShadows = false;
        }
        return go;
    }

    private Material CreateEmissiveMaterial(Color color)
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit") 
                     ?? Shader.Find("Sprites/Default") 
                     ?? Shader.Find("Standard");
        Material m = new Material(shader)
        {
            color = color,
            hideFlags = HideFlags.DontSave
        };
        if (m.HasProperty("_EmissionColor"))
        {
            m.EnableKeyword("_EMISSION");
            m.SetColor("_EmissionColor", color);
        }
        return m;
    }

    public void UpdateAllVisuals()
    {
        if (visualsRoot == null)
        {
            Build3DVisuals();
        }

        visualsRoot.SetActive(show3DVisuals);
        if (!show3DVisuals) return;

        // 1. Origin Point Sphere
        if (originPointObj != null)
        {
            originPointObj.transform.position = graspMidpoint;
            originPointObj.transform.localScale = Vector3.one * (originPointRadius * 2f);
        }

        // 2. Central Pointing Vector
        if (centerShaft != null && centerHead != null)
        {
            // Position Shaft starting from origin point outwards
            centerShaft.transform.position = graspMidpoint + centerPointingVector * (vectorLength * 0.5f);
            if (centerPointingVector.sqrMagnitude > 0.0001f)
            {
                centerShaft.transform.rotation = Quaternion.FromToRotation(Vector3.up, centerPointingVector);
            }
            centerShaft.transform.localScale = new Vector3(shaftRadius * 2f, vectorLength * 0.5f, shaftRadius * 2f);

            // Position Head at the tip of the vector
            centerHead.transform.position = graspMidpoint + centerPointingVector * vectorLength;
            centerHead.transform.localScale = Vector3.one * (shaftRadius * 3.5f);
        }
    }

    private void CleanupVisuals()
    {
        if (visualsRoot != null)
        {
            DestroyImmediate(visualsRoot);
            visualsRoot = null;
        }
    }

    private void OnDrawGizmos()
    {
        if (!showSceneGizmos || leftFingerLink == null || rightFingerLink == null) return;

        UpdateTrackingMath();

        // 1. Origin Point
        Gizmos.color = originPointColor;
        Gizmos.DrawSphere(graspMidpoint, originPointRadius);

        // 2. Central Pointing Vector
        Gizmos.color = vectorColor;
        DrawGizmoArrow(graspMidpoint, centerPointingVector * vectorLength, vectorColor);
    }

    private void DrawGizmoArrow(Vector3 origin, Vector3 vector, Color color)
    {
        Gizmos.color = color;
        Vector3 target = origin + vector;
        Gizmos.DrawLine(origin, target);

        Vector3 right = Vector3.Cross(vector.normalized, Vector3.up);
        if (right.sqrMagnitude < 0.001f) right = Vector3.Cross(vector.normalized, Vector3.right);
        right.Normalize();
        Vector3 up = Vector3.Cross(vector.normalized, right);

        float headSize = vector.magnitude * 0.15f;
        Gizmos.DrawLine(target, target - vector.normalized * headSize + right * (headSize * 0.4f));
        Gizmos.DrawLine(target, target - vector.normalized * headSize - right * (headSize * 0.4f));
        Gizmos.DrawLine(target, target - vector.normalized * headSize + up * (headSize * 0.4f));
        Gizmos.DrawLine(target, target - vector.normalized * headSize - up * (headSize * 0.4f));
    }
}
