using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Ur10eRg2Moveit;  // CollisionObjectMsg
using RosMessageTypes.Shape;           // SolidPrimitiveMsg
using RosMessageTypes.Std;             // HeaderMsg, ColorRGBAMsg
using RosMessageTypes.Geometry;        // PoseMsg, PointMsg, QuaternionMsg, Vector3Msg
using RosMessageTypes.Visualization;   // MarkerMsg
using System.Text;
using System.Globalization;

/// Sends every BoxCollider in `obstacles` (table, basket walls, ...) to MoveIt as a collision object,
/// and streams exact oriented boxes (OBB) + dynamic spheres to IVPF.
public class PlanningSceneSync : MonoBehaviour
{
    [Header("MoveIt Collision Obstacles")]
    [Tooltip("Same object as HarvestPoseClient.robotBase.")]
    public Transform robotBase;
    [Tooltip("MoveIt planning frame, normally the robot's base_link.")]
    public string frameId = "base_link";
    public string topic = "/collision_object";
    [Tooltip("Extra size added to every box dimension (metres) so the planner keeps a safety buffer.")]
    public float margin = 0.02f;
    public List<BoxCollider> obstacles = new List<BoxCollider>();

    [Header("Dynamic Sphere Obstacles (MoveIt + RViz)")]
    [Tooltip("Drag your flying SphereCollider(s) here.")]
    public List<SphereCollider> dynamicSpheres = new List<SphereCollider>();
    [Tooltip("Extra radius buffer (metres) for moving obstacles so RRT keeps a wider margin.")]
    public float dynamicSphereMargin = 0.06f;
    public float dynamicPublishRateHz = 12f;

    float nextDynamicPublishTime;

    [Header("IVPF Real-Time Obstacle Stream")]
    public string ivpfObstaclesTopic = "/ivpf/obstacles";
    public float ivpfPublishRateHz = 30f;

    float nextIvpfPublishTime;
    readonly Dictionary<int, Vector3> prevSphereWorldPos = new Dictionary<int, Vector3>();
    readonly Dictionary<int, float> prevSphereTime = new Dictionary<int, float>();

    [Header("Tomato Visual Marker (RViz)")]
    [Tooltip("Drag your Tomato GameObject here so RViz displays it live.")]
    public Transform tomato;
    public string tomatoMarkerTopic = "/tomato_marker";
    [Tooltip("Diameter of the red sphere in RViz (metres).")]
    public float tomatoDiameter = 0.08f;
    public float markerPublishRateHz = 20f;

    [Header("End-Effector Trail (RViz)")]
    [Tooltip("Drag tool0 or GripPoint here to trace the arm's path in RViz.")]
    public Transform trailTarget;
    public string trailMarkerTopic = "/arm_trail_marker";
    public float minTrailStep = 0.01f;
    public int maxTrailPoints = 1000;

    readonly List<PointMsg> trailPoints = new List<PointMsg>();
    Vector3 lastTrailWorldPos;
    bool hasLastTrailPos;

    ROSConnection ros;
    float nextMarkerTime;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher(topic, "moveit_msgs/CollisionObject");
        ros.RegisterPublisher<MarkerMsg>(tomatoMarkerTopic);
        ros.RegisterPublisher<MarkerMsg>(trailMarkerTopic);
        ros.RegisterPublisher<StringMsg>(ivpfObstaclesTopic);

        Invoke(nameof(PublishAll), 1.0f);
    }

    void Update()
    {
        if (robotBase == null || ros == null) return;

        // 1. MoveIt /collision_object (12 Hz)
        if (dynamicSpheres.Count > 0 && Time.time >= nextDynamicPublishTime)
        {
            nextDynamicPublishTime = Time.time + (1f / Mathf.Max(1f, dynamicPublishRateHz));
            PublishDynamicSpheres();
        }

        // 2. IVPF obstacle positions + orientations + velocities (30 Hz)
        if (Time.time >= nextIvpfPublishTime)
        {
            nextIvpfPublishTime = Time.time + (1f / Mathf.Max(1f, ivpfPublishRateHz));
            PublishIvpfObstacles();
        }

        // 3. Visual markers
        if (tomato == null || Time.time < nextMarkerTime) return;
        nextMarkerTime = Time.time + (1f / Mathf.Max(1f, markerPublishRateHz));
        PublishTomatoMarker();
        UpdateTrailMarker();
    }

    [ContextMenu("Publish Obstacles")]
    public void PublishAll()
    {
        if (ros == null) ros = ROSConnection.GetOrCreateInstance();

        if (robotBase == null)
        {
            Debug.LogError("[PlanningSceneSync] Cannot publish: robotBase is unassigned in the Inspector!");
            return;
        }

        int publishedCount = 0;
        foreach (var box in obstacles)
        {
            if (box != null)
            {
                Publish(box);
                publishedCount++;
            }
        }
        Debug.Log($"[PlanningSceneSync] Finished publishing {publishedCount} obstacle(s) to MoveIt.");
    }

    void Publish(BoxCollider box)
    {
        Transform t = box.transform;
        Vector3 worldCenter = t.TransformPoint(box.center);
        Vector3 size = Vector3.Scale(box.size, t.lossyScale);
        Quaternion worldRot = t.rotation;

        Vector3 lp = robotBase.InverseTransformPoint(worldCenter);
        Quaternion lr = Quaternion.Inverse(robotBase.rotation) * worldRot;

        var pose = new PoseMsg(
            new PointMsg(lp.z, -lp.x, lp.y),
            new QuaternionMsg(-lr.z, lr.x, -lr.y, lr.w)
        );

        var msg = new CollisionObjectMsg
        {
            header = new HeaderMsg { frame_id = frameId },
            id = box.gameObject.name,
            primitives = new[]
            {
                new SolidPrimitiveMsg
                {
                    type = SolidPrimitiveMsg.BOX,
                    dimensions = new double[]
                    {
                        Mathf.Abs(size.z) + margin,
                        Mathf.Abs(size.x) + margin,
                        Mathf.Abs(size.y) + margin
                    }
                }
            },
            primitive_poses = new[] { pose },
            operation = CollisionObjectMsg.ADD
        };

        ros.Publish(topic, msg);
        Debug.Log($"[PlanningScene] Published '{msg.id}' to '{topic}'.");
    }

    void PublishTomatoMarker()
    {
        Vector3 lp = robotBase.InverseTransformPoint(tomato.position);
        Quaternion lr = Quaternion.Inverse(robotBase.rotation) * tomato.rotation;

        var marker = new MarkerMsg
        {
            header = new HeaderMsg { frame_id = frameId },
            ns = "tomato",
            id = 0,
            type = MarkerMsg.SPHERE,
            action = MarkerMsg.ADD,
            pose = new PoseMsg(
                new PointMsg(lp.z, -lp.x, lp.y),
                new QuaternionMsg(-lr.z, lr.x, -lr.y, lr.w)
            ),
            scale = new Vector3Msg(tomatoDiameter, tomatoDiameter, tomatoDiameter),
            color = new ColorRGBAMsg(0.85f, 0.1f, 0.1f, 1.0f)
        };

        ros.Publish(tomatoMarkerTopic, marker);
    }

    void UpdateTrailMarker()
    {
        if (Time.timeSinceLevelLoad < 0.3f) return;
        if (trailTarget == null || robotBase == null || ros == null) return;

        Vector3 worldPos = trailTarget.position;
        if (hasLastTrailPos && Vector3.Distance(worldPos, lastTrailWorldPos) < minTrailStep)
            return;

        lastTrailWorldPos = worldPos;
        hasLastTrailPos = true;

        Vector3 lp = robotBase.InverseTransformPoint(worldPos);
        trailPoints.Add(new PointMsg(lp.z, -lp.x, lp.y));
        if (trailPoints.Count > maxTrailPoints)
            trailPoints.RemoveAt(0);

        var marker = new MarkerMsg
        {
            header = new HeaderMsg { frame_id = frameId },
            ns = "arm_trail",
            id = 1,
            type = MarkerMsg.LINE_STRIP,
            action = MarkerMsg.ADD,
            pose = new PoseMsg(new PointMsg(0, 0, 0), new QuaternionMsg(0, 0, 0, 1)),
            scale = new Vector3Msg(0.008, 0, 0),
            color = new ColorRGBAMsg(0.0f, 0.85f, 1.0f, 1.0f),
            points = trailPoints.ToArray()
        };

        ros.Publish(trailMarkerTopic, marker);
    }

    void PublishDynamicSpheres()
    {
        foreach (var sphere in dynamicSpheres)
        {
            if (sphere == null || !sphere.gameObject.activeInHierarchy) continue;

            Transform t = sphere.transform;
            Vector3 worldCenter = t.TransformPoint(sphere.center);
            float maxScale = Mathf.Max(
                Mathf.Abs(t.lossyScale.x),
                Mathf.Abs(t.lossyScale.y),
                Mathf.Abs(t.lossyScale.z)
            );
            double radius = (sphere.radius * maxScale) + dynamicSphereMargin;

            Vector3 lp = robotBase.InverseTransformPoint(worldCenter);
            Quaternion lr = Quaternion.Inverse(robotBase.rotation) * t.rotation;

            var pose = new PoseMsg(
                new PointMsg(lp.z, -lp.x, lp.y),
                new QuaternionMsg(-lr.z, lr.x, -lr.y, lr.w)
            );

            var msg = new CollisionObjectMsg
            {
                header = new HeaderMsg { frame_id = frameId },
                id = sphere.gameObject.name,
                primitives = new[]
                {
                    new SolidPrimitiveMsg
                    {
                        type = SolidPrimitiveMsg.SPHERE,
                        dimensions = new double[] { radius }
                    }
                },
                primitive_poses = new[] { pose },
                operation = CollisionObjectMsg.ADD
            };

            ros.Publish(topic, msg);
        }
    }

    void PublishIvpfObstacles()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append("{\"obstacles\":[");
        bool first = true;

        // 1) Static oriented boxes (exact same pos + size + quat as MoveIt/RViz)
        foreach (var box in obstacles)
        {
            if (box == null || !box.gameObject.activeInHierarchy) continue;
            if (box.gameObject.name == "Table" || box.gameObject.name == "Floor") continue;

            Transform t = box.transform;
            Vector3 wc = t.TransformPoint(box.center);
            Vector3 size = Vector3.Scale(box.size, t.lossyScale);
            Vector3 lp = robotBase.InverseTransformPoint(wc);
            Quaternion lr = Quaternion.Inverse(robotBase.rotation) * t.rotation;

            // Unity (x, y, z) -> ROS (z, -x, y) and quaternion (-z, x, -y, w)
            double px = lp.z, py = -lp.x, pz = lp.y;
            double sx = Mathf.Abs(size.z) + margin;
            double sy = Mathf.Abs(size.x) + margin;
            double sz = Mathf.Abs(size.y) + margin;
            double qx = -lr.z, qy = lr.x, qz = -lr.y, qw = lr.w;

            if (!first) sb.Append(",");
            first = false;
            sb.AppendFormat(ci,
                "{{\"id\":\"{0}\",\"type\":\"box\",\"pos\":[{1:F4},{2:F4},{3:F4}],\"size\":[{4:F4},{5:F4},{6:F4}],\"quat\":[{7:F5},{8:F5},{9:F5},{10:F5}],\"vel\":[0,0,0]}}",
                box.gameObject.name, px, py, pz, sx, sy, sz, qx, qy, qz, qw);
        }

        // 2) Dynamic spheres (position + radius + velocity in ROS base_link frame)
        foreach (var sphere in dynamicSpheres)
        {
            if (sphere == null || !sphere.gameObject.activeInHierarchy) continue;

            Transform t = sphere.transform;
            Vector3 wc = t.TransformPoint(sphere.center);
            float maxScale = Mathf.Max(Mathf.Abs(t.lossyScale.x), Mathf.Abs(t.lossyScale.y), Mathf.Abs(t.lossyScale.z));
            double radius = sphere.radius * maxScale;

            Vector3 worldVel = Vector3.zero;
            var mover = sphere.GetComponent<DynamicObstacleMover>();
            if (mover != null)
            {
                worldVel = mover.CurrentVelocity;
            }
            else
            {
                int key = sphere.GetInstanceID();
                if (prevSphereWorldPos.TryGetValue(key, out Vector3 prevPos))
                {
                    float dt = Time.time - prevSphereTime[key];
                    if (dt > 1e-4f) worldVel = (wc - prevPos) / dt;
                }
                prevSphereWorldPos[key] = wc;
                prevSphereTime[key] = Time.time;
            }

            Vector3 lp = robotBase.InverseTransformPoint(wc);
            Vector3 lv = Quaternion.Inverse(robotBase.rotation) * worldVel;

            if (!first) sb.Append(",");
            first = false;
            sb.AppendFormat(ci,
                "{{\"id\":\"{0}\",\"type\":\"sphere\",\"pos\":[{1:F4},{2:F4},{3:F4}],\"radius\":{4:F4},\"vel\":[{5:F4},{6:F4},{7:F4}]}}",
                sphere.gameObject.name, lp.z, -lp.x, lp.y, radius, lv.z, -lv.x, lv.y);
        }

        sb.Append("]}");
        ros.Publish(ivpfObstaclesTopic, new StringMsg(sb.ToString()));
    }
}