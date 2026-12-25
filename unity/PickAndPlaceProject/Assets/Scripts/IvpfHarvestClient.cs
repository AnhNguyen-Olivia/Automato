using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// Closed-loop real-time harvest client driven by ROS ivpf_controller.py (30-50 Hz).
public class IvpfHarvestClient : MonoBehaviour
{
    ROSConnection ros;

    [Header("ROS Topics")]
    public string heldObjectTopic = "/ivpf/held_object";
    public string targetPoseTopic = "/ivpf/target_pose";
    public string jointCmdTopic = "/ivpf/joint_cmd";
    public string statusTopic = "/ivpf/status";
    public string frameId = "base_link";

    [Header("Scene References")]
    public Transform tomatoTarget;
    public Transform placementTarget;
    public Transform robotBase;
    public Transform tool0;
    public Transform gripAttachPoint;
    public Transform stemTarget;

    [Header("Grasp Settings (copy exact values from HarvestPoseClient)")]
    public bool topDownGrasp = true;
    public float graspYawDegrees = 90f;
    public Vector3 graspEuler = Vector3.zero;
    public Vector3 moveItFrameCorrectionEuler = Vector3.zero;
    public float graspHeightOffset = 0f;
    public float stemOffsetAboveTop = 0.02f;
    public float approachHeight = 0.06f;
    public float gripperOpen = 0.0f;
    public float gripperClosed = 0.6f;
    public float stepTimeout = 35f;
    public float gripperSettleTime = 0.8f;

    [Header("Drive Tuning")]
    public float driveStiffness = 100000f;
    public float driveDamping = 10000f;
    public float driveForceLimit = 10000f;
    public float jointSmoothing = 0.65f;

    [System.Serializable]
    public class GripperJointSetting
    {
        public string linkName;
        public float multiplier = 1f;
    }

    [Header("Gripper Links")]
    public List<GripperJointSetting> gripperJoints = new List<GripperJointSetting>
    {
        new GripperJointSetting { linkName = "left_outer_knuckle",  multiplier =  1f },
        new GripperJointSetting { linkName = "left_inner_knuckle",  multiplier = -1f },
        new GripperJointSetting { linkName = "left_inner_finger",   multiplier =  1f },
        new GripperJointSetting { linkName = "right_outer_knuckle", multiplier = -1f },
        new GripperJointSetting { linkName = "right_inner_knuckle", multiplier = -1f },
        new GripperJointSetting { linkName = "right_inner_finger",  multiplier =  1f },
    };
    public float gripperStiffness = 20000f;
    public float gripperDamping = 2000f;
    public float gripperForceLimit = 200f;

    static readonly Dictionary<string, string> jointToLink = new Dictionary<string, string>
    {
        { "shoulder_pan_joint",  "shoulder_link"  },
        { "shoulder_lift_joint", "upper_arm_link" },
        { "elbow_joint",         "forearm_link"   },
        { "wrist_1_joint",       "wrist_1_link"   },
        { "wrist_2_joint",       "wrist_2_link"   },
        { "wrist_3_joint",       "wrist_3_link"   },
    };

    readonly Dictionary<string, ArticulationBody> joints = new Dictionary<string, ArticulationBody>();
    readonly Dictionary<string, ArticulationBody> gripperBodies = new Dictionary<string, ArticulationBody>();
    readonly Dictionary<string, float> latestTargetsDeg = new Dictionary<string, float>();

    Vector3 toolApproachLocal = Vector3.forward;
    float tcpOffset = 0.2022f;
    bool hasJointCmd = false;
    uint currentStepSeq = 0;
    uint reachedStepSeq = 0;
    bool sequenceRunning = false;
    bool isHolding = false;

    Transform grabbedOriginalParent;
    Rigidbody grabbedRb;

    void Start()
    {
        // Unique per-run starting ID prevents stale REACHED:<seq> messages from a prior Play session
        currentStepSeq = (uint)(Random.Range(100, 9000) * 100);
        reachedStepSeq = 0;

        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PoseStampedMsg>(targetPoseTopic);
        ros.RegisterPublisher<StringMsg>(heldObjectTopic);
        ros.Subscribe<JointStateMsg>(jointCmdTopic, OnJointCmdReceived);
        ros.Subscribe<StringMsg>(statusTopic, OnStatusReceived);

        // Reset any active target left in ivpf_controller.py from a previous Play run
        ros.Publish(heldObjectTopic, new StringMsg("{\"holding\":false,\"reset\":true}"));

        FindJoints();
        CalibrateTcp();
    }

    void FindJoints()
    {
        joints.Clear();
        gripperBodies.Clear();
        Transform root = robotBase != null ? robotBase.root : transform.root;
        foreach (var ab in root.GetComponentsInChildren<ArticulationBody>())
        {
            foreach (var kv in jointToLink)
                if (ab.name == kv.Value) joints[kv.Key] = ab;
            foreach (var g in gripperJoints)
                if (ab.name == g.linkName) gripperBodies[g.linkName] = ab;
        }
        foreach (var ab in joints.Values)
        {
            var d = ab.xDrive;
            d.stiffness = driveStiffness;
            d.damping = driveDamping;
            d.forceLimit = driveForceLimit;
            // Keep the standing drive target set by Ur10eStartPose / Inspector instead of resetting to 0
            ab.xDrive = d;
            ab.useGravity = false;
        }
    }

    void CalibrateTcp()
    {
        Transform tool = tool0 != null ? tool0 : (gripAttachPoint != null ? gripAttachPoint.parent : null);
        if (tool == null || gripAttachPoint == null) return;
        float dist = Vector3.Distance(tool.position, gripAttachPoint.position);
        if (dist >= 0.02f)
        {
            toolApproachLocal = tool.InverseTransformPoint(gripAttachPoint.position).normalized;
            tcpOffset = dist;
            Debug.Log($"[IVPF TCP] axis={toolApproachLocal}, offset={tcpOffset:F3} m");
        }
    }

    void OnJointCmdReceived(JointStateMsg msg)
    {
        for (int i = 0; i < msg.name.Length && i < msg.position.Length; i++)
            latestTargetsDeg[msg.name[i]] = (float)(msg.position[i] * Mathf.Rad2Deg);
        hasJointCmd = true;
    }

    void OnStatusReceived(StringMsg msg)
    {
        if (msg == null || string.IsNullOrEmpty(msg.data)) return;
        if (msg.data == "REACHED")
        {
            reachedStepSeq = currentStepSeq;
        }
        else if (msg.data.StartsWith("REACHED:") &&
                 uint.TryParse(msg.data.Substring(8), out uint seq))
        {
            reachedStepSeq = seq;
        }
    }

    void FixedUpdate()
    {
        if (!hasJointCmd) return;
        foreach (var kv in latestTargetsDeg)
        {
            if (!joints.TryGetValue(kv.Key, out var ab)) continue;
            var d = ab.xDrive;
            d.target = Mathf.Lerp(d.target, kv.Value, jointSmoothing);
            ab.xDrive = d;
        }
    }

    Quaternion GraspRotation()
    {
        if (!topDownGrasp) return Quaternion.Euler(graspEuler);
        Quaternion pointDown = Quaternion.FromToRotation(toolApproachLocal.normalized, Vector3.down);
        return Quaternion.AngleAxis(graspYawDegrees, Vector3.up) * pointDown;
    }

    Vector3 GraspPoint()
    {
        if (stemTarget != null) return stemTarget.position;
        if (tomatoTarget != null)
        {
            var col = tomatoTarget.GetComponentInChildren<Collider>();
            if (col != null)
                return new Vector3(col.bounds.center.x, col.bounds.max.y + stemOffsetAboveTop, col.bounds.center.z);
            return tomatoTarget.position + Vector3.up * graspHeightOffset;
        }
        return Vector3.zero;
    }

    public void OnHarvestButtonClicked()
    {
        if (!sequenceRunning) StartCoroutine(RunIvpfSequence());
    }

    IEnumerator RunIvpfSequence()
    {
        sequenceRunning = true;

        if (tomatoTarget == null || placementTarget == null || robotBase == null)
        {
            Debug.LogError("[IVPF] Assign tomatoTarget, placementTarget, and robotBase in the Inspector.");
            sequenceRunning = false;
            yield break;
        }

        Rigidbody tomatoRb = tomatoTarget.GetComponent<Rigidbody>();
        bool tomatoWasKinematic = tomatoRb != null && tomatoRb.isKinematic;
        if (tomatoRb != null) tomatoRb.isKinematic = true;

        Quaternion grasp = GraspRotation();
        Vector3 up = Vector3.up * approachHeight;

        Vector3 tomatoFlange = GraspPoint() - (grasp * toolApproachLocal.normalized) * tcpOffset;
        Vector3 basketFlange = placementTarget.position - (grasp * toolApproachLocal.normalized) * tcpOffset;
        Transform tool = tool0 != null ? tool0 : gripAttachPoint.parent;
        Vector3 homeFlange = tool.position;

        var steps = new (Vector3 pos, float grip, string label)[]
        {
            (tomatoFlange + up, gripperOpen,   "Hover over tomato"),
            (tomatoFlange,      gripperOpen,   "Descend to tomato"),
            (tomatoFlange,      gripperClosed, "Grasp tomato"),
            (tomatoFlange + up, gripperClosed, "Lift tomato"),
            (basketFlange + up, gripperClosed, "Move above basket"),
            (basketFlange,      gripperClosed, "Lower into basket"),
            (basketFlange,      gripperOpen,   "Release tomato"),
            (basketFlange + up, gripperOpen,   "Lift from basket"),
            (homeFlange,        gripperOpen,   "Return home"),
        };

        foreach (var s in steps)
        {
            if (s.label == "Grasp tomato" || s.label == "Release tomato")
            {
                ApplyGripper(s.grip);
                yield return new WaitForSeconds(gripperSettleTime);
            }
            else
            {
                yield return MoveWithIvpf(s.pos, grasp, s.grip, s.label);
            }

            if (s.label == "Grasp tomato") AttachObject(tomatoTarget);
            else if (s.label == "Release tomato") DetachObject(tomatoTarget);
        }

        if (!isHolding && tomatoRb != null) tomatoRb.isKinematic = tomatoWasKinematic;
        sequenceRunning = false;
        Debug.Log("[IVPF] Harvest sequence complete.");
    }

    IEnumerator MoveWithIvpf(Vector3 worldPos, Quaternion worldRot, float gripRad, string label)
    {
        currentStepSeq++;
        uint mySeq = currentStepSeq;

        Vector3 lp = robotBase.InverseTransformPoint(worldPos);
        Quaternion lr = Quaternion.Inverse(robotBase.rotation) * worldRot * Quaternion.Euler(moveItFrameCorrectionEuler);

        var msg = new PoseStampedMsg
        {
            header = new HeaderMsg { frame_id = $"{frameId}#{mySeq}" },
            pose = new PoseMsg(
                new PointMsg(lp.z, -lp.x, lp.y),
                new QuaternionMsg(-lr.z, lr.x, -lr.y, lr.w)
            )
        };

        Transform tool = tool0 != null ? tool0 : (gripAttachPoint != null ? gripAttachPoint.parent : null);
        float startDist = tool != null ? Vector3.Distance(tool.position, worldPos) : 0.5f;
        float allowedTime = Mathf.Max(stepTimeout, 15f + startDist * 20f);

        ros.Publish(targetPoseTopic, msg);
        Debug.Log($"[IVPF] [{label}] #{mySeq} ROS pos=({lp.z:F3}, {-lp.x:F3}, {lp.y:F3}) | timeout={allowedTime:F1}s");

        float t0 = Time.time;
        yield return new WaitUntil(() => reachedStepSeq == mySeq || Time.time - t0 > allowedTime);

        if (reachedStepSeq != mySeq)
        {
            float remDist = tool != null ? Vector3.Distance(tool.position, worldPos) : -1f;
            Debug.LogWarning($"[IVPF] [{label}] #{mySeq} timed out after {allowedTime:F1}s (Unity tool0 dist={remDist:F3}m).");
        }

        ApplyGripper(gripRad);
        yield return new WaitForSeconds(0.15f);
    }

    void ApplyGripper(float radians)
    {
        foreach (var g in gripperJoints)
        {
            if (!gripperBodies.TryGetValue(g.linkName, out var ab)) continue;
            var d = ab.xDrive;
            d.stiffness = gripperStiffness;
            d.damping = gripperDamping;
            d.forceLimit = gripperForceLimit;
            d.target = radians * g.multiplier * Mathf.Rad2Deg;
            ab.xDrive = d;
        }
    }

    void IgnoreRobotCollisions(Transform obj, bool ignore)
    {
        if (robotBase == null || obj == null) return;
        var objCols = obj.GetComponentsInChildren<Collider>();
        var robotCols = robotBase.GetComponentsInChildren<Collider>();
        foreach (var a in objCols)
            foreach (var b in robotCols)
                if (a != null && b != null && a != b && !b.transform.IsChildOf(obj))
                    Physics.IgnoreCollision(a, b, ignore);
    }

    void PublishHeldObject(Transform obj)
    {
        if (ros == null || robotBase == null) return;
        if (obj == null)
        {
            ros.Publish(heldObjectTopic, new StringMsg("{\"holding\":false}"));
            return;
        }

        var col = obj.GetComponentInChildren<Collider>();
        Vector3 worldCenter = col != null ? col.bounds.center : obj.position;
        float radius = col != null
            ? Mathf.Max(col.bounds.extents.x, col.bounds.extents.y, col.bounds.extents.z)
            : 0.06f;

        Vector3 lp = robotBase.InverseTransformPoint(worldCenter);
        string json = string.Format(
            CultureInfo.InvariantCulture,
            "{{\"holding\":true,\"pos\":[{0:F4},{1:F4},{2:F4}],\"radius\":{3:F4}}}",
            lp.z, -lp.x, lp.y, radius);

        ros.Publish(heldObjectTopic, new StringMsg(json));
    }

    void AttachObject(Transform obj)
    {
        if (obj == null || gripAttachPoint == null) return;
        grabbedRb = obj.GetComponent<Rigidbody>();
        if (grabbedRb != null) grabbedRb.isKinematic = true;
        IgnoreRobotCollisions(obj, true);
        grabbedOriginalParent = obj.parent;
        obj.SetParent(gripAttachPoint, true);
        isHolding = true;
        PublishHeldObject(obj);
    }

    void DetachObject(Transform obj)
    {
        if (obj == null) return;
        obj.SetParent(grabbedOriginalParent, true);
        IgnoreRobotCollisions(obj, false);
        if (grabbedRb != null) grabbedRb.isKinematic = false;
        isHolding = false;
        PublishHeldObject(null);
    }
}