using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// Streams the 6 UR10e arm joint angles (in radians) from Unity to ROS
/// so RViz's live Scene Robot stays synchronized with Unity and /tomato_marker.
public class JointStatePublisher : MonoBehaviour
{
    [Header("Robot References")]
    [Tooltip("Drag the root of your UR10e robot (e.g. same robotBase used in PlanningSceneSync).")]
    public Transform robotRoot;

    [Tooltip("Auto-filled on Start if left empty. Order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3.")]
    public ArticulationBody[] armJoints = new ArticulationBody[6];

    [Header("ROS Settings")]
    public string topicName = "/unity_joint_states";
    public float publishRateHz = 20f;

    [Tooltip("Enable only if your arm moves via xDrive.target while jointPosition stays at 0.")]
    public bool useDriveTargetInstead = false;

    static readonly string[] RosJointNames =
    {
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint"
    };

    static readonly string[] DefaultLinkNames =
    {
        "shoulder_link",
        "upper_arm_link",
        "forearm_link",
        "wrist_1_link",
        "wrist_2_link",
        "wrist_3_link"
    };

    ROSConnection ros;
    float nextPublishTime;

    void Start()
    {
        AutoFindArmJointsIfMissing();

        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<JointStateMsg>(topicName);
    }

    [ContextMenu("Auto-Find Arm Joints")]
    public void AutoFindArmJointsIfMissing()
    {
        if (armJoints == null || armJoints.Length != 6)
            armJoints = new ArticulationBody[6];

        bool anyMissing = false;
        for (int i = 0; i < 6; i++)
        {
            if (armJoints[i] == null) { anyMissing = true; break; }
        }
        if (!anyMissing) return;

        if (robotRoot == null)
        {
            Debug.LogWarning("[JointStatePublisher] Assign robotRoot or fill all 6 armJoints in the Inspector.");
            return;
        }

        var bodies = robotRoot.GetComponentsInChildren<ArticulationBody>(true);
        for (int i = 0; i < 6; i++)
        {
            if (armJoints[i] != null) continue;
            foreach (var ab in bodies)
            {
                if (ab.gameObject.name == DefaultLinkNames[i])
                {
                    armJoints[i] = ab;
                    break;
                }
            }
            if (armJoints[i] == null)
                Debug.LogWarning($"[JointStatePublisher] Could not auto-find '{DefaultLinkNames[i]}'. Assign it manually.");
        }
    }

    void Update()
    {
        if (ros == null || armJoints == null || armJoints.Length != 6) return;
        if (Time.time < nextPublishTime) return;
        nextPublishTime = Time.time + (1f / Mathf.Max(1f, publishRateHz));

        double[] positions = new double[6];
        for (int i = 0; i < 6; i++)
        {
            var ab = armJoints[i];
            if (ab == null)
            {
                positions[i] = 0.0;
            }
            else if (useDriveTargetInstead)
            {
                positions[i] = ab.xDrive.target * Mathf.Deg2Rad;
            }
            else
            {
                positions[i] = ab.jointPosition.dofCount > 0 ? ab.jointPosition[0] : 0.0;
            }
        }

        var msg = new JointStateMsg
        {
            header = new HeaderMsg(),
            name = RosJointNames,
            position = positions,
            velocity = new double[0],
            effort = new double[0]
        };

        ros.Publish(topicName, msg);
    }
}