using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;

[DefaultExecutionOrder(-200)]
public class UR10eStandingPose : MonoBehaviour
{
    [Header("Startup Pose")]
    [Tooltip("Atomically initialize UR10e to the standing ready pose before frame 1.")]
    public bool startInReadyPose = true;

    public static readonly Dictionary<string, float> ReadyPoseRadians = new Dictionary<string, float>
    {
        { "shoulder_pan_joint",   0.0f    },
        { "shoulder_lift_joint", -2.18f   },
        { "elbow_joint",          1.92f   },
        { "wrist_1_joint",       -1.31f   },
        { "wrist_2_joint",       -1.5708f },
        { "wrist_3_joint",        0.0f    },
    };

    private static readonly Dictionary<string, string> LinkToJointFallback = new Dictionary<string, string>
    {
        { "shoulder_link",  "shoulder_pan_joint"  },
        { "upper_arm_link", "shoulder_lift_joint" },
        { "forearm_link",   "elbow_joint"         },
        { "wrist_1_link",   "wrist_1_joint"       },
        { "wrist_2_link",   "wrist_2_joint"       },
        { "wrist_3_link",   "wrist_3_joint"       },
    };

    void Awake()
    {
        if (!startInReadyPose) return;

        var joints = CollectArmJoints(transform);
        var root = FindArticulationRoot(joints.Values);
        if (root == null) return;

        foreach (var kv in joints)
        {
            if (!ReadyPoseRadians.TryGetValue(kv.Key, out float readyRad)) continue;
            var ab = kv.Value;
            var d = ab.xDrive;
            d.target = readyRad * Mathf.Rad2Deg;
            ab.xDrive = d;
            ab.useGravity = false;
        }

        var dofIndices = new List<int>();
        var positions = new List<float>();
        var velocities = new List<float>();
        root.GetDofStartIndices(dofIndices);
        root.GetJointPositions(positions);
        root.GetJointVelocities(velocities);

        for (int i = 0; i < velocities.Count; i++)
            velocities[i] = 0f;

        foreach (var kv in joints)
        {
            if (kv.Value.dofCount > 0 && ReadyPoseRadians.TryGetValue(kv.Key, out float readyRad))
            {
                int idx = dofIndices[kv.Value.index];
                if (idx >= 0 && idx < positions.Count)
                    positions[idx] = readyRad;
            }
        }

        root.SetJointPositions(positions);
        root.SetJointVelocities(velocities);
    }

    public static Dictionary<string, ArticulationBody> CollectArmJoints(Transform rootTransform)
    {
        var result = new Dictionary<string, ArticulationBody>();
        foreach (var ab in rootTransform.GetComponentsInChildren<ArticulationBody>(true))
        {
            string jName = ResolveJointName(ab);
            if (!string.IsNullOrEmpty(jName) && ReadyPoseRadians.ContainsKey(jName) && !result.ContainsKey(jName))
                result[jName] = ab;
        }
        return result;
    }

    public static ArticulationBody FindArticulationRoot(IEnumerable<ArticulationBody> bodies)
    {
        foreach (var ab in bodies)
        {
            ArticulationBody cur = ab;
            while (cur.transform.parent != null)
            {
                var p = cur.transform.parent.GetComponentInParent<ArticulationBody>();
                if (p == null) break;
                cur = p;
            }
            return cur;
        }
        return null;
    }

    private static string ResolveJointName(ArticulationBody ab)
    {
        foreach (var comp in ab.GetComponents<Component>())
        {
            if (comp == null) continue;
            Type t = comp.GetType();
            if (!t.Name.Contains("UrdfJoint")) continue;

            for (Type cur = t; cur != null && cur != typeof(MonoBehaviour); cur = cur.BaseType)
            {
                var f = cur.GetField("jointName", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly);
                if (f != null && f.FieldType == typeof(string))
                {
                    string val = f.GetValue(comp) as string;
                    if (!string.IsNullOrEmpty(val)) return val;
                }
                var p = cur.GetProperty("JointName", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly)
                     ?? cur.GetProperty("jointName", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly);
                if (p != null && p.PropertyType == typeof(string))
                {
                    string val = p.GetValue(comp) as string;
                    if (!string.IsNullOrEmpty(val)) return val;
                }
            }
        }

        if (LinkToJointFallback.TryGetValue(ab.gameObject.name, out string fallback))
            return fallback;
        if (ReadyPoseRadians.ContainsKey(ab.gameObject.name))
            return ab.gameObject.name;

        return null;
    }

#if UNITY_EDITOR
    [UnityEditor.MenuItem("Tools/UR10e/Apply and Bake Standing Pose")]
    public static void MenuBakeStandingPose() => ApplyPoseToSceneRobot(useReadyPose: true);

    [UnityEditor.MenuItem("Tools/UR10e/Reset Pose to URDF Zero")]
    public static void MenuResetZeroPose() => ApplyPoseToSceneRobot(useReadyPose: false);

    private static void ApplyPoseToSceneRobot(bool useReadyPose)
    {
        if (Application.isPlaying)
        {
            Debug.LogWarning("[UR10eStandingPose] Exit Play mode before baking the scene pose.");
            return;
        }

#if UNITY_2023_1_OR_NEWER
        var allBodies = UnityEngine.Object.FindObjectsByType<ArticulationBody>(FindObjectsSortMode.None);
#else
        var allBodies = UnityEngine.Object.FindObjectsOfType<ArticulationBody>();
#endif
        var armJoints = new Dictionary<string, ArticulationBody>();
        foreach (var ab in allBodies)
        {
            string jName = ResolveJointName(ab);
            if (!string.IsNullOrEmpty(jName) && ReadyPoseRadians.ContainsKey(jName) && !armJoints.ContainsKey(jName))
                armJoints[jName] = ab;
        }

        var root = FindArticulationRoot(armJoints.Values);
        if (root == null || armJoints.Count == 0)
        {
            Debug.LogError("[UR10eStandingPose] Could not find UR10e ArticulationBody joints in the active scene.");
            return;
        }

        // Ensure runtime Awake() snap component is attached to the robot root
        var initializer = root.GetComponent<UR10eStandingPose>();
        if (initializer == null)
            initializer = UnityEditor.Undo.AddComponent<UR10eStandingPose>(root.gameObject);
        initializer.startInReadyPose = useReadyPose;

        var abToName = new Dictionary<ArticulationBody, string>();
        foreach (var kv in armJoints) abToName[kv.Value] = kv.Key;

        // Traverse top-down so parent transforms update before children
        foreach (var ab in root.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (!abToName.TryGetValue(ab, out string jointName)) continue;
            if (!ReadyPoseRadians.TryGetValue(jointName, out float readyRad)) continue;

            var parentAb = ab.transform.parent != null
                ? ab.transform.parent.GetComponentInParent<ArticulationBody>()
                : null;
            if (parentAb == null) continue;

            UnityEditor.Undo.RecordObject(ab, "Bake UR10e Pose");
            UnityEditor.Undo.RecordObject(ab.transform, "Bake UR10e Pose");

            // Lock parentAnchor at URDF 0-rad neutral pose so Unity and MoveIt stay aligned
            if (ab.matchAnchors)
                ab.matchAnchors = false;

            float angleDeg = useReadyPose ? readyRad * Mathf.Rad2Deg : 0f;

            Vector3 pAnchorPos = parentAb.transform.TransformPoint(ab.parentAnchorPosition);
            Quaternion pAnchorRot = parentAb.transform.rotation * ab.parentAnchorRotation;
            Quaternion targetJointRot = pAnchorRot * Quaternion.AngleAxis(angleDeg, Vector3.right);

            Quaternion childRot = targetJointRot * Quaternion.Inverse(ab.anchorRotation);
            Vector3 childPos = pAnchorPos - (childRot * ab.anchorPosition);
            ab.transform.SetPositionAndRotation(childPos, childRot);

            var d = ab.xDrive;
            d.target = angleDeg;
            ab.xDrive = d;
            ab.useGravity = false;

            UnityEditor.EditorUtility.SetDirty(ab);
            UnityEditor.EditorUtility.SetDirty(ab.transform);
        }

        UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(root.gameObject.scene);
        UnityEditor.SceneManagement.EditorSceneManager.SaveOpenScenes();
        Debug.Log(useReadyPose
            ? "[UR10eStandingPose] Baked standing pose, attached runtime initializer to " + root.name + ", and saved scene."
            : "[UR10eStandingPose] Reset arm to URDF zero pose and saved scene.");
    }
#endif
}
