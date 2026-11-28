using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Precision Controller for JetArm 6DOF robot.
/// Features Kinematic Rigid Mode to completely eliminate oscillations and dynamic cross-coupling:
///     - Joints move in lockstep without inertia lag or oscillation.
///     - One joint does not affect the movement or position of any other joint.
///     - Zero gravity sag or bounce.
/// 
/// Controls:
///     Joint 1 (Base Yaw):       A (Left)  / Q (Right)
///     Joint 2 (Shoulder Pitch): S (Down)  / W (Up)
///     Joint 3 (Elbow Pitch):    D (Down)  / E (Up)
///     Joint 4 (Wrist Pitch):    F (Down)  / R (Up)
///     Joint 5 (Wrist Roll):     G (CCW)   / T (CW)
///     Gripper (Close / Open):   H (Close) / Y (Open)
///     Pose Reset:               Z
/// </summary>
public class JetArmController : MonoBehaviour
{
    [Header("Joint Mode (Zero Oscillation & Lockstep Motion)")]
    [Tooltip("When enabled, joint angles are locked strictly in lockstep. Eliminates physics oscillation, inertia lag, and cross-coupling completely.")]
    public bool kinematicRigidMode = true;

    [Tooltip("Disable gravity on robot arm links so gravity does not cause spring deflection or oscillation.")]
    public bool disableArmGravity = true;

    [Header("Joint Motor Drive Settings")]
    public float jointStiffness = 500000f;
    public float jointDamping = 1000f;
    public float jointForceLimit = 10000000f;
    public float jointFriction = 5f;
    public float bodyLinearDamping = 0.0f;
    public float bodyAngularDamping = 0.0f;

    [Header("Collision Filtering")]
    [Tooltip("Automatically disable collisions between all robot parts to avoid internal physics explosions.")]
    public bool ignoreInternalSelfCollisions = true;

    [Tooltip("Automatically disable collision between robot base/links and workspace floor.")]
    public bool ignoreFloorCollision = true;

    [Header("Joint Angle Targets (Degrees)")]
    [Range(-120f, 120f)] public float joint1_BaseYaw = 0f;
    [Range(-120f, 120f)] public float joint2_ShoulderPitch = 0f;
    [Range(-120f, 120f)] public float joint3_ElbowPitch = 0f;
    [Range(-120f, 120f)] public float joint4_WristPitch = 0f;
    [Range(-120f, 120f)] public float joint5_WristRoll = 0f;
    [Range(0f, 1f)] public float gripperOpen = 0.5f; // 0 = closed, 1 = open

    [Header("On-Screen Interactive UI & Controls")]
    [Tooltip("Display an on-screen interactive control panel with draggable sliders in the Game view")]
    public bool showOnScreenUI = true;
    public KeyCode toggleUIKey = KeyCode.U;

    [Header("Tabletop Collision Protection & Safety Guard")]
    [Tooltip("Automatically monitor arm and end-effector distance to tabletop. If any part breaches the safe clearance, reset to Home Pose.")]
    public bool enableTableCollisionProtection = true;

    [Tooltip("Minimum allowable clearance (meters) above the tabletop plane in robot base coordinates")]
    public float tableClearanceThreshold = 0.010f; // 10 mm clearance

    [Tooltip("Reference transform for the robot base mounting plane (Y=0 is tabletop)")]
    public Transform robotBase;

    [Tooltip("End effector / gripper tip transform")]
    public Transform endEffector;

    [Tooltip("Collider representing the tabletop")]
    public Collider tableCollider;

    [Header("Keyboard Teleop Settings")]
    public bool enableKeyboardControl = true;
    public float manualSpeed = 45f; // deg/sec
    public float gripperSpeed = 1.5f; // per sec

    private bool tableCollisionTriggered = false;
    private float tableAlertTimer = 0f;
    private int tableCollisionCount = 0;
    private string lastCollisionPart = "";

    private ArticulationBody joint1Body;
    private ArticulationBody joint2Body;
    private ArticulationBody joint3Body;
    private ArticulationBody joint4Body;
    private ArticulationBody joint5Body;

    // Gripper linkage bodies
    private ArticulationBody gripperRBody;
    private ArticulationBody gripperLBody;
    private ArticulationBody gripperRInBody;
    private ArticulationBody gripperROutBody;
    private ArticulationBody gripperLInBody;
    private ArticulationBody gripperLOutBody;

    private void Awake()
    {
        InitializeJoints();
        InitializeTabletopReferences();
        ApplyStabilitySettings();
        ApplyCollisionFiltering();
    }

    private void Start()
    {
        InitializeJoints();
        InitializeTabletopReferences();
        ApplyStabilitySettings();
        ApplyCollisionFiltering();
        SetReadyPosition();
    }

    private void OnValidate()
    {
        ApplyStabilitySettings();
        UpdateJointTargets();
    }

    public void InitializeJoints()
    {
        var bodies = GetComponentsInChildren<ArticulationBody>(true);
        foreach (var body in bodies)
        {
            switch (body.name)
            {
                case "link1": joint1Body = body; break;
                case "link2": joint2Body = body; break;
                case "link3": joint3Body = body; break;
                case "link4": joint4Body = body; break;
                case "link5": joint5Body = body; break;

                // Gripper links
                case "r_link": gripperRBody = body; break;
                case "l_link": gripperLBody = body; break;
                case "r_in_link": gripperRInBody = body; break;
                case "r_out_link": gripperROutBody = body; break;
                case "l_in_link": gripperLInBody = body; break;
                case "l_out_link": gripperLOutBody = body; break;
            }
        }
    }

    public void ApplyStabilitySettings()
    {
        Physics.defaultSolverIterations = Mathf.Max(Physics.defaultSolverIterations, 40);
        Physics.defaultSolverVelocityIterations = Mathf.Max(Physics.defaultSolverVelocityIterations, 20);

        var bodies = GetComponentsInChildren<ArticulationBody>(true);
        foreach (var body in bodies)
        {
            if (body.isRoot)
            {
                body.immovable = true;
            }
            body.useGravity = !disableArmGravity;
            body.linearDamping = bodyLinearDamping;
            body.angularDamping = bodyAngularDamping;
            body.jointFriction = jointFriction;
            body.solverIterations = 40;
            body.solverVelocityIterations = 20;

            if (body.jointType == ArticulationJointType.RevoluteJoint)
            {
                var drive = body.xDrive;
                drive.stiffness = jointStiffness;
                drive.damping = jointDamping;
                drive.forceLimit = jointForceLimit;
                body.xDrive = drive;
            }
        }
    }

    public void ApplyCollisionFiltering()
    {
        if (!gameObject.scene.IsValid() || !gameObject.scene.isLoaded) return;

        if (ignoreInternalSelfCollisions)
        {
            var colliders = GetComponentsInChildren<Collider>(true);
            for (int i = 0; i < colliders.Length; i++)
            {
                if (colliders[i] == null || !colliders[i].gameObject.scene.IsValid()) continue;
                for (int j = i + 1; j < colliders.Length; j++)
                {
                    if (colliders[j] == null || !colliders[j].gameObject.scene.IsValid()) continue;
                    Physics.IgnoreCollision(colliders[i], colliders[j], true);
                }
            }

            if (ignoreFloorCollision)
            {
                var floorObj = GameObject.Find("WorkspaceFloor");
                if (floorObj != null)
                {
                    var floorCol = floorObj.GetComponent<Collider>();
                    if (floorCol != null && floorCol.gameObject.scene.IsValid())
                    {
                        foreach (var c in colliders)
                        {
                            if (c != null && c.gameObject.scene.IsValid())
                            {
                                Physics.IgnoreCollision(c, floorCol, true);
                            }
                        }
                    }
                }
            }
        }
    }

    public void SetStraightPosition()
    {
        joint1_BaseYaw = 0f;
        joint2_ShoulderPitch = 0f;
        joint3_ElbowPitch = 0f;
        joint4_WristPitch = 0f;
        joint5_WristRoll = 0f;
        gripperOpen = 0.5f;
        UpdateJointTargets();
    }

    public void SetReadyPosition()
    {
        joint1_BaseYaw = 0f;
        joint2_ShoulderPitch = 35f;
        joint3_ElbowPitch = -55f;
        joint4_WristPitch = -35f;
        joint5_WristRoll = 0f;
        gripperOpen = 0.5f;
        UpdateJointTargets();
    }

    private void Update()
    {
        // Press M to toggle between Manual Teleoperation and RL Model Inference
        if (Input.GetKeyDown(KeyCode.M))
        {
            enableKeyboardControl = !enableKeyboardControl;
            var bp = GetComponent<Unity.MLAgents.Policies.BehaviorParameters>();
            if (bp != null)
            {
                bp.BehaviorType = enableKeyboardControl 
                    ? Unity.MLAgents.Policies.BehaviorType.HeuristicOnly 
                    : Unity.MLAgents.Policies.BehaviorType.InferenceOnly;
            }
        }

        if (enableKeyboardControl)
        {
            HandleKeyboardInput();
        }
        UpdateJointTargets();
        CheckTabletopProximity();
    }

    private void FixedUpdate()
    {
        if (kinematicRigidMode)
        {
            UpdateJointTargets();
        }
        CheckTabletopProximity();
    }

    private void OnGUI()
    {
        if (Event.current.type == EventType.KeyDown && Event.current.keyCode == toggleUIKey)
        {
            showOnScreenUI = !showOnScreenUI;
        }

        // Prominent Alert Banner on Tabletop Collision
        if (tableAlertTimer > 0f)
        {
            tableAlertTimer -= Time.deltaTime;
            float boxW = 520;
            float boxH = 52;
            Rect alertRect = new Rect((Screen.width - boxW) / 2, 20, boxW, boxH);
            GUI.color = new Color(0.9f, 0.15f, 0.15f, 0.95f);
            GUI.Box(alertRect, "");
            GUI.color = Color.white;
            GUI.Label(new Rect(alertRect.x + 12, alertRect.y + 5, boxW - 24, 22), 
                $"<size=13><b>⚠ TABLETOP HIT PREVENTED ({lastCollisionPart})!</b></size>");
            GUI.Label(new Rect(alertRect.x + 12, alertRect.y + 27, boxW - 24, 20), 
                $"<size=11>Motion breached table surface. Arm safely reset to Home Pose ({tableCollisionCount} prevented).</size>");
        }

        if (!showOnScreenUI) return;

        float panelWidth = 340;
        float panelHeight = 370;
        float margin = 16;
        Rect panelRect = new Rect(Screen.width - panelWidth - margin, margin, panelWidth, panelHeight);

        GUI.Box(panelRect, "<b>JetArm Digital Twin Control Panel</b>");
        GUILayout.BeginArea(new Rect(panelRect.x + 12, panelRect.y + 26, panelWidth - 24, panelHeight - 32));

        GUILayout.Label($"<b>Mode:</b> {(enableKeyboardControl ? "<color=#4cd137>Interactive Teleop (Active)</color>" : "<color=#fbc531>RL Inference</color>")}");
        GUILayout.Label($"<b>Table Guard:</b> {(tableAlertTimer > 0f ? "<color=red><b>HIT - RESET TO HOME</b></color>" : "<color=#4cd137>Active (Auto-Reset)</color>")}");

        // J1 Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"J1 (Base Yaw): {joint1_BaseYaw:F1}°", GUILayout.Width(140));
        joint1_BaseYaw = GUILayout.HorizontalSlider(joint1_BaseYaw, -135f, 135f);
        GUILayout.EndHorizontal();

        // J2 Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"J2 (Shoulder): {joint2_ShoulderPitch:F1}°", GUILayout.Width(140));
        joint2_ShoulderPitch = GUILayout.HorizontalSlider(joint2_ShoulderPitch, -30f, 85f);
        GUILayout.EndHorizontal();

        // J3 Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"J3 (Elbow): {joint3_ElbowPitch:F1}°", GUILayout.Width(140));
        joint3_ElbowPitch = GUILayout.HorizontalSlider(joint3_ElbowPitch, -135f, 0f);
        GUILayout.EndHorizontal();

        // J4 Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"J4 (Wrist Pitch): {joint4_WristPitch:F1}°", GUILayout.Width(140));
        joint4_WristPitch = GUILayout.HorizontalSlider(joint4_WristPitch, -80f, 80f);
        GUILayout.EndHorizontal();

        // J5 Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"J5 (Wrist Roll): {joint5_WristRoll:F1}°", GUILayout.Width(140));
        joint5_WristRoll = GUILayout.HorizontalSlider(joint5_WristRoll, -120f, 120f);
        GUILayout.EndHorizontal();

        // Gripper Slider
        GUILayout.BeginHorizontal();
        GUILayout.Label($"Gripper: {(gripperOpen * 100f):F0}%", GUILayout.Width(140));
        gripperOpen = GUILayout.HorizontalSlider(gripperOpen, 0f, 1f);
        GUILayout.EndHorizontal();

        GUILayout.Space(6);
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("Ready Pose")) SetReadyPosition();
        if (GUILayout.Button("Straight")) SetStraightPosition();
        if (GUILayout.Button("Grip Cls")) gripperOpen = 0.0f;
        if (GUILayout.Button("Grip Opn")) gripperOpen = 1.0f;
        GUILayout.EndHorizontal();

        GUILayout.Space(6);
        GUILayout.Label("<size=10><b>Keys:</b> Q/A=J1 | W/S=J2 | E/D=J3 | R/F=J4 | T/G=J5\nY/H=Grip | Z=Reset | Press 'U' to toggle UI</size>");

        GUILayout.EndArea();
    }

    private void HandleKeyboardInput()
    {
        float delta = manualSpeed * Time.deltaTime;
        float gripDelta = gripperSpeed * Time.deltaTime;

        // Joint 1 (Base Yaw): A / Q [-90, 90]
        if (Input.GetKey(KeyCode.A)) joint1_BaseYaw = Mathf.Clamp(joint1_BaseYaw - delta, -135f, 135f);
        if (Input.GetKey(KeyCode.Q)) joint1_BaseYaw = Mathf.Clamp(joint1_BaseYaw + delta, -135f, 135f);

        // Joint 2 (Shoulder Pitch): S (backward/up) / W (forward/down) [0, 85]
        if (Input.GetKey(KeyCode.W)) joint2_ShoulderPitch = Mathf.Clamp(joint2_ShoulderPitch + delta, -30f, 85f);
        if (Input.GetKey(KeyCode.S)) joint2_ShoulderPitch = Mathf.Clamp(joint2_ShoulderPitch - delta, -30f, 85f);

        // Joint 3 (Elbow Pitch): D (bend down) / E (straighten up) [-90, 0]
        if (Input.GetKey(KeyCode.D)) joint3_ElbowPitch = Mathf.Clamp(joint3_ElbowPitch - delta, -135f, 0f);
        if (Input.GetKey(KeyCode.E)) joint3_ElbowPitch = Mathf.Clamp(joint3_ElbowPitch + delta, -135f, 0f);

        // Joint 4 (Wrist Pitch): F (tilt down) / R (tilt up) [-80, 80]
        if (Input.GetKey(KeyCode.F)) joint4_WristPitch = Mathf.Clamp(joint4_WristPitch - delta, -80f, 80f);
        if (Input.GetKey(KeyCode.R)) joint4_WristPitch = Mathf.Clamp(joint4_WristPitch + delta, -80f, 80f);

        // Joint 5 (Wrist Roll): G / T [-120, 120]
        if (Input.GetKey(KeyCode.G)) joint5_WristRoll = Mathf.Clamp(joint5_WristRoll - delta, -120f, 120f);
        if (Input.GetKey(KeyCode.T)) joint5_WristRoll = Mathf.Clamp(joint5_WristRoll + delta, -120f, 120f);

        // Gripper (Opening / Closing): H (Close) / Y (Open) (also support C / V)
        if (Input.GetKey(KeyCode.H) || Input.GetKey(KeyCode.C))
            gripperOpen = Mathf.Clamp01(gripperOpen - gripDelta);
        if (Input.GetKey(KeyCode.Y) || Input.GetKey(KeyCode.V))
            gripperOpen = Mathf.Clamp01(gripperOpen + gripDelta);

        // Reset pose
        if (Input.GetKeyDown(KeyCode.Z))
        {
            SetReadyPosition();
        }
    }

    public void UpdateJointTargets()
    {
        SetTarget(joint1Body, joint1_BaseYaw);
        SetTarget(joint2Body, joint2_ShoulderPitch);
        SetTarget(joint3Body, joint3_ElbowPitch);
        SetTarget(joint4Body, joint4_WristPitch);
        SetTarget(joint5Body, joint5_WristRoll);

        // Gripper motion: 0.0 = fully closed (touching), 1.0 = fully open (wide)
        // Never allow negative angles so fingers can never cross each other
        float gripAngle = Mathf.Clamp01(gripperOpen) * 45f;
        SetTarget(gripperRBody, gripAngle);
        SetTarget(gripperLBody, -gripAngle);
        SetTarget(gripperRInBody, -gripAngle);
        SetTarget(gripperROutBody, gripAngle);
        SetTarget(gripperLInBody, -gripAngle);
        SetTarget(gripperLOutBody, gripAngle);
    }

    private void SetTarget(ArticulationBody body, float targetDegrees)
    {
        if (body != null && body.jointType == ArticulationJointType.RevoluteJoint)
        {
            if (kinematicRigidMode)
            {
                // Directly lock joint position to target angle with zero velocity accumulation
                body.jointPosition = new ArticulationReducedSpace(targetDegrees * Mathf.Deg2Rad);
                body.jointVelocity = new ArticulationReducedSpace(0f);
            }

            var drive = body.xDrive;
            drive.target = targetDegrees;
            drive.stiffness = jointStiffness;
            drive.damping = jointDamping;
            drive.forceLimit = jointForceLimit;
            body.xDrive = drive;
        }
    }

    public void InitializeTabletopReferences()
    {
        if (robotBase == null)
        {
            var allTrans = GetComponentsInChildren<Transform>(true);
            foreach (var t in allTrans)
            {
                if (t.name == "base_link" || t.name == "robot_base" || t.name == "base")
                {
                    robotBase = t;
                    break;
                }
            }
            if (robotBase == null) robotBase = transform;
        }

        if (endEffector == null)
        {
            var allTrans = GetComponentsInChildren<Transform>(true);
            foreach (var t in allTrans)
            {
                if (t.name == "EndEffector" || t.name == "endEffector" || t.name == "ee_link")
                {
                    endEffector = t;
                    break;
                }
            }
        }

        if (tableCollider == null)
        {
            var tableObj = GameObject.FindWithTag("Table");
            if (tableObj != null)
            {
                tableCollider = tableObj.GetComponent<Collider>();
            }
        }
    }

    public void CheckTabletopProximity()
    {
        if (!enableTableCollisionProtection) return;
        if (robotBase == null) InitializeTabletopReferences();

        float minY = float.MaxValue;
        Transform lowestPart = null;

        Transform[] extremityPoints = {
            endEffector,
            gripperROutBody != null ? gripperROutBody.transform : null,
            gripperLOutBody != null ? gripperLOutBody.transform : null,
            gripperRInBody != null ? gripperRInBody.transform : null,
            gripperLInBody != null ? gripperLInBody.transform : null,
            gripperRBody != null ? gripperRBody.transform : null,
            gripperLBody != null ? gripperLBody.transform : null,
            joint5Body != null ? joint5Body.transform : null,
            joint4Body != null ? joint4Body.transform : null,
            joint3Body != null ? joint3Body.transform : null
        };

        foreach (var pt in extremityPoints)
        {
            if (pt == null) continue;
            float localY = (robotBase != null) 
                ? robotBase.InverseTransformPoint(pt.position).y 
                : pt.position.y;

            if (localY < minY)
            {
                minY = localY;
                lowestPart = pt;
            }
        }

        if (minY < tableClearanceThreshold)
        {
            OnTableCollisionDetected(minY, lowestPart != null ? lowestPart.name : "Arm Link");
        }
    }

    public void OnTableCollisionDetected(float localY, string partName)
    {
        tableCollisionCount++;
        tableCollisionTriggered = true;
        tableAlertTimer = 3.0f;
        lastCollisionPart = partName;

        Debug.LogWarning($"<color=red>[JetArm Table Guard]</color> Tabletop proximity breach detected by <b>{partName}</b> at local Y = {localY * 1000f:F1} mm (Safety threshold: {tableClearanceThreshold * 1000f:F1} mm). Command aborted: resetting arm back to Home Pose!");

        // Automatically reset arm back to safe Home (Ready) Pose
        SetReadyPosition();
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (enableTableCollisionProtection && (collision.gameObject.CompareTag("Table") || collision.gameObject.name.ToLower().Contains("table")))
        {
            OnTableCollisionDetected(0f, collision.collider.name);
        }
    }

    private void OnTriggerEnter(Collider other)
    {
        if (enableTableCollisionProtection && (other.CompareTag("Table") || other.name.ToLower().Contains("table")))
        {
            OnTableCollisionDetected(0f, other.name);
        }
    }
}
