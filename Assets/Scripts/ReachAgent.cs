using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class ReachAgent : Agent
{
    [Header("Refs")]
    public ArticulationBody[] joints;     // revolute joints, base to tip
    public Transform robotBase, endEffector, cube, uprightRef;
    public Rigidbody cubeBody;

    [Header("Settings")]
    public float stepDeg = 1.5f;
    [Tooltip("Table height in the ROBOT BASE's local frame (not world space). 0 = base sits on the table.")]
    public float tableLocalY = 0f;
    [Tooltip("Debug switch: false = touching the table height does NOT end the episode.")]
    public bool terminateOnTableHeight = true;
    public float uprightWeight = 0.3f;    // max total upright bonus per episode, per the paper

    [Header("Success / Shaping")]
    public bool useDistanceSuccess = true;
    public float successDistance = 0.06f; // meters, end effector to cube center (paper: ~0.057)
    [Tooltip("Terminal reward for success. Must clearly beat the SAC entropy bonus you forfeit by ending the episode.")]
    public float successReward = 5f;
    [Tooltip("Dense progress reward per meter moved toward the cube. Set 0 to disable.")]
    public float shapingWeight = 0.0f;

    [Header("Target Spawning (Cylindrical, in robotBase local frame)")]
    // NOTE: Unity keeps the values saved in the Inspector. Edit them there too.
    public float spawnRadiusMin = 0.15f;
    public float spawnRadiusMax = 0.28f;
    public float spawnAngleMin = -45f;
    public float spawnAngleMax = 45f;
    public float spawnHeightMin = 0.05f;
    public float spawnHeightMax = 0.15f;

    [Header("Debug")]
    public bool verboseLogs = false;      // keep false when training 36 arenas
    public bool drawSpawnGizmo = true;
    [Tooltip("Heuristic Only mode: send random actions, to reproduce what an untrained agent does. Leave off for keyboard/all-stop.")]
    public bool heuristicRandom = false;
    [Tooltip("Print the last few steps before the first N table_height terminations (across all arenas). Turn off after diagnosing.")]
    public bool dumpTableHeightTrajectory = true;
    public int maxDumps = 6;

    bool episodeDone;
    int actionsSinceReset;
    float[] targets;
    float prevDist = -1f;
    float prevEeY = float.NaN, eeYBefore = float.NaN;
    bool touchedTarget, touchedTable;
    Vector3 lastSpawnWorld;
    static int dumpsDone;
    readonly Queue<string> hist = new Queue<string>();
    const int HistLen = 8;
    Vector3 prevEeWorld, baseWorld0;
    bool havePrevEe;
    float eeStepDist;

    readonly float[] readyPose   = { 0f, 35f, -55f, -35f, 0f };
    readonly float[] lowerLimits = { -135f, -30f, -135f, -80f, -120f };
    readonly float[] upperLimits = {  135f,  85f,    0f,  80f,  120f };

    public override void Initialize()
    {
        targets = new float[joints.Length];
        if (MaxStep == 0) MaxStep = 300;
        baseWorld0 = robotBase.position;

        if (cubeBody != null)
        {
            cubeBody.useGravity = false;
            cubeBody.isKinematic = true;
        }
    }

    public override void OnEpisodeBegin()
    {
        episodeDone = false;
        actionsSinceReset = 0;
        prevDist = -1f;
        prevEeY = float.NaN; eeYBefore = float.NaN;
        hist.Clear(); havePrevEe = false; eeStepDist = 0f;
        touchedTarget = touchedTable = false;

        for (int i = 0; i < joints.Length; i++)
        {
            if (joints[i] == null) continue;

            float initialAngle = (i < readyPose.Length) ? readyPose[i] : 0f;
            targets[i] = initialAngle;

            var d = joints[i].xDrive;
            d.target = initialAngle;
            if (i < lowerLimits.Length) d.lowerLimit = lowerLimits[i];
            if (i < upperLimits.Length) d.upperLimit = upperLimits[i];
            joints[i].xDrive = d;

            if (joints[i].dofCount > 0 && joints[i].jointType != ArticulationJointType.FixedJoint)
            {
                joints[i].jointPosition = new ArticulationReducedSpace(initialAngle * Mathf.Deg2Rad);
                joints[i].jointVelocity = new ArticulationReducedSpace(0f);
            }
            joints[i].velocity = Vector3.zero;
            joints[i].angularVelocity = Vector3.zero;
        }

        float radius = Random.Range(spawnRadiusMin, spawnRadiusMax);
        float angle  = Random.Range(spawnAngleMin, spawnAngleMax) * Mathf.Deg2Rad;
        float height = Random.Range(spawnHeightMin, spawnHeightMax);

        var local = new Vector3(radius * Mathf.Sin(angle), height, radius * Mathf.Cos(angle));
        lastSpawnWorld = robotBase.TransformPoint(local);
        cube.position = lastSpawnWorld;
        if (cubeBody != null && !cubeBody.isKinematic)
        {
            cubeBody.linearVelocity = Vector3.zero;
            cubeBody.angularVelocity = Vector3.zero;
        }

        Physics.SyncTransforms();
    }

    public override void CollectObservations(VectorSensor s)
    {
        s.AddObservation(robotBase.InverseTransformPoint(cube.position));
        s.AddObservation(robotBase.InverseTransformPoint(endEffector.position));
        s.AddObservation(endEffector.InverseTransformPoint(cube.position));
        
    }

    public override void OnActionReceived(ActionBuffers a)
    {
        if (episodeDone) return;
        actionsSinceReset++;

        // 1. Apply action
        for (int i = 0; i < joints.Length; i++)
        {
            int act = a.DiscreteActions[i] - 1;   // {0,1,2} -> {-1,0,+1}
            var d = joints[i].xDrive;
            float lower = (i < lowerLimits.Length) ? lowerLimits[i] : d.lowerLimit;
            float upper = (i < upperLimits.Length) ? upperLimits[i] : d.upperLimit;
            targets[i] = Mathf.Clamp(targets[i] + act * stepDeg, lower, upper);
            d.target = targets[i];
            joints[i].xDrive = d;
        }

        // 2. Posture reward
        float upright = Mathf.Max(0f, Vector3.Dot(uprightRef.up, Vector3.up));
        AddReward(uprightWeight * upright / MaxStep);
        AddReward(-1f / MaxStep);

        // 3. Dense shaping
        float dist = Vector3.Distance(endEffector.position, cube.position);
        if (shapingWeight > 0f && prevDist >= 0f)
            AddReward(shapingWeight * Mathf.Clamp(prevDist - dist, -0.05f, 0.05f));
        prevDist = dist;

        float eeLocalY = robotBase.InverseTransformPoint(endEffector.position).y;
        eeYBefore = prevEeY;      // height at the previous decision (for jump diagnostics)
        prevEeY = eeLocalY;
        if (verboseLogs)   // last few steps, printed when a table_height episode ends
        {
            hist.Enqueue($"step {actionsSinceReset}: eeY={eeLocalY:F3}  joints(deg/radps): {JointDump()}");
            while (hist.Count > 6) hist.Dequeue();
        }
        Vector3 eeWorld = endEffector.position;
        eeStepDist = havePrevEe ? Vector3.Distance(eeWorld, prevEeWorld) : 0f;   // meters moved in one decision step
        prevEeWorld = eeWorld; havePrevEe = true;
        if (dumpTableHeightTrajectory && dumpsDone < maxDumps) Record();

        // Diagnostics: where does the episode really start? (TensorBoard: Environment/Debug/*)
        if (actionsSinceReset == 3)
        {
            Academy.Instance.StatsRecorder.Add("Debug/ee_local_y_start", eeLocalY);
            Academy.Instance.StatsRecorder.Add("Debug/dist_start", dist);
            if (joints.Length > 0 && joints[0] != null)
                Academy.Instance.StatsRecorder.Add("Debug/root_offset_start",
                    Vector3.Distance(joints[0].transform.position, robotBase.position));
        }

        // 4. Ignore events while the reset settles
        if (actionsSinceReset <= 2)
        {
            touchedTarget = touchedTable = false;
            return;
        }

        // 5. Termination (success has priority)
        if (touchedTarget || (useDistanceSuccess && dist < successDistance))
        { Finish(successReward, "success", eeLocalY, dist); return; }

        if (touchedTable) { Finish(-1f, "table_touch", eeLocalY, dist); return; }

        if (terminateOnTableHeight && eeLocalY < tableLocalY + 0.005f)
        { Finish(-1f, "table_height", eeLocalY, dist); return; }

        if (StepCount >= MaxStep - 1) { Finish(-1f, "timeout", eeLocalY, dist); return; }
    }

    public void OnTouchTarget() { touchedTarget = true; }
    public void OnTouchTable()  { touchedTable  = true; }

    void Finish(float reward, string tag, float eeLocalY, float dist)
    {
        if (episodeDone) return;
        episodeDone = true;
        AddReward(reward);

        var stats = Academy.Instance.StatsRecorder;
        stats.Add($"End/{tag}", 1f, StatAggregationMethod.Sum);
        stats.Add("Debug/ee_local_y_end", eeLocalY);
        stats.Add("Debug/dist_end", dist);
        if (!float.IsNaN(eeYBefore)) stats.Add("Debug/ee_y_prev_at_end", eeYBefore);

        // Episode length per outcome, and the jump size for table_height events only
        stats.Add($"Len/{tag}", StepCount);
        if (tag == "table_height" && !float.IsNaN(eeYBefore))
        {
            stats.Add("Debug/th_prev_y", eeYBefore);
            stats.Add("Debug/th_jump", eeYBefore - eeLocalY);
        }
        if (joints.Length > 0 && joints[0] != null)
            stats.Add("Debug/root_offset_end", Vector3.Distance(joints[0].transform.position, robotBase.position));
        if (verboseLogs && tag == "table_height")
            Debug.Log("[TABLE_HEIGHT history]\n" + string.Join("\n", hist));
        stats.Add("Debug/ee_step_dist_end", eeStepDist);
        stats.Add("Debug/base_moved_end", (robotBase.position - baseWorld0).magnitude);
        stats.Add("Debug/joint_track_err_end_deg", JointTrackErrDeg());
        if (tag == "table_height" && dumpTableHeightTrajectory && dumpsDone < maxDumps)
        {
            dumpsDone++;
            Debug.Log("[TABLE_HEIGHT TRAJECTORY #" + dumpsDone + "] " + name + "\n" + string.Join("\n", hist));
        }

        if (verboseLogs)
        {
            string color = reward > 0 ? "green" : "red";
            Debug.Log($"<color={color}>[{tag.ToUpper()}]</color> step {StepCount} eeY={eeLocalY:F3} dist={dist:F3} return={GetCumulativeReward():F3}");
        }

        EndEpisode();
    }

    void Record()
    {
        var l = robotBase.InverseTransformPoint(endEffector.position);
        var b = robotBase.position;
        var sb = new StringBuilder();
        sb.Append($"step {actionsSinceReset}: eeLocal=({l.x:F3},{l.y:F3},{l.z:F3}) eeStep={eeStepDist:F3} base=({b.x:F2},{b.y:F2},{b.z:F2}) joints(actual/target deg)=[");
        for (int i = 0; i < joints.Length; i++)
        {
            float deg = (joints[i] != null && joints[i].dofCount > 0) ? joints[i].jointPosition[0] * Mathf.Rad2Deg : 0f;
            sb.Append($"{deg:F0}/{targets[i]:F0}");
            if (i < joints.Length - 1) sb.Append(' ');
        }
        sb.Append(']');
        hist.Enqueue(sb.ToString());
        while (hist.Count > HistLen) hist.Dequeue();
    }

    float JointTrackErrDeg()
    {
        float sum = 0f; int n = 0;
        for (int i = 0; i < joints.Length; i++)
        {
            if (joints[i] == null || joints[i].dofCount == 0) continue;
            sum += Mathf.Abs(joints[i].jointPosition[0] * Mathf.Rad2Deg - targets[i]); n++;
        }
        return n > 0 ? sum / n : 0f;
    }

    // Q/W/E/R/T = joint +, A/S/D/F/G = joint -. Needs Heuristic Only + Old/Both input handling.
    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var da = actionsOut.DiscreteActions;
        for (int i = 0; i < da.Length; i++) da[i] = 1;
        if (heuristicRandom)
        {
            for (int i = 0; i < da.Length; i++) da[i] = Random.Range(0, 3);
            return;
        }

#if ENABLE_LEGACY_INPUT_MANAGER
        KeyCode[] up   = { KeyCode.Q, KeyCode.W, KeyCode.E, KeyCode.R, KeyCode.T, KeyCode.Y };
        KeyCode[] down = { KeyCode.A, KeyCode.S, KeyCode.D, KeyCode.F, KeyCode.G, KeyCode.H };
        for (int i = 0; i < Mathf.Min(da.Length, up.Length); i++)
        {
            if (Input.GetKey(up[i]))   da[i] = 2;
            if (Input.GetKey(down[i])) da[i] = 0;
        }
#endif
    }

    string JointDump()
    {
        var sb = new System.Text.StringBuilder();
        for (int i = 0; i < joints.Length; i++)
        {
            if (joints[i] == null || joints[i].dofCount == 0) continue;
            sb.Append($"j{i}={joints[i].jointPosition[0] * Mathf.Rad2Deg:F0}/{joints[i].jointVelocity[0]:F1} ");
        }
        return sb.ToString();
    }

    void OnDrawGizmosSelected()
    {
        if (!drawSpawnGizmo || robotBase == null) return;
        Gizmos.color = Color.yellow;
        float[] rs = { spawnRadiusMin, spawnRadiusMax };
        float[] hs = { spawnHeightMin, spawnHeightMax };
        float[] angs = { spawnAngleMin, spawnAngleMax };
        foreach (var r in rs) foreach (var h in hs) foreach (var ang in angs)
        {
            float rad = ang * Mathf.Deg2Rad;
            var p = robotBase.TransformPoint(new Vector3(r * Mathf.Sin(rad), h, r * Mathf.Cos(rad)));
            Gizmos.DrawWireSphere(p, 0.01f);
        }
        Gizmos.color = Color.red;
        Gizmos.DrawSphere(lastSpawnWorld, 0.015f);
    }
}
