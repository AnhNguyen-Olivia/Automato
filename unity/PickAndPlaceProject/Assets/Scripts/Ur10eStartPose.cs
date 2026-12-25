using System.Collections.Generic;
using UnityEngine;
#if UNITY_EDITOR
using UnityEditor;
#endif

/// Bakes the UR10e into a standing initial pose directly in the Unity scene (Edit Mode)
/// while keeping the URDF 0-degree anchors locked so ROS joint angles stay accurate.
[DefaultExecutionOrder(-100)]
public class Ur10eStartPose : MonoBehaviour
{
    [Header("Robot Reference")]
    [Tooltip("Assign ur10e_rg2 or base_link, or leave empty if attached directly to ur10e_rg2.")]
    public Transform robotRoot;

    [Header("Standing Initial Pose (degrees, matching ROS URDF signs)")]
    public float shoulderPanDeg  =    0f;
    public float shoulderLiftDeg = -125f;
    public float elbowDeg        =  110f;
    public float wrist1Deg       =  -75f;
    public float wrist2Deg       =  -90f;
    public float wrist3Deg       =    0f;

    [Header("Drive Hold Settings")]
    public float driveStiffness  = 100000f;
    public float driveDamping    = 10000f;
    public float driveForceLimit = 10000f;

    static readonly string[] OrderedLinks =
    {
        "shoulder_link",
        "upper_arm_link",
        "forearm_link",
        "wrist_1_link",
        "wrist_2_link",
        "wrist_3_link",
    };

    Dictionary<string, float> TargetMap(bool zeroPose = false) => new Dictionary<string, float>
    {
        { "shoulder_link",  zeroPose ? 0f : shoulderPanDeg  },
        { "upper_arm_link", zeroPose ? 0f : shoulderLiftDeg },
        { "forearm_link",   zeroPose ? 0f : elbowDeg        },
        { "wrist_1_link",   zeroPose ? 0f : wrist1Deg       },
        { "wrist_2_link",   zeroPose ? 0f : wrist2Deg       },
        { "wrist_3_link",   zeroPose ? 0f : wrist3Deg       },
    };

    void Start()
    {
        Transform searchRoot = robotRoot != null ? robotRoot : transform;
        var targets = TargetMap();
        int applied = 0;

        foreach (var ab in searchRoot.GetComponentsInChildren<ArticulationBody>())
        {
            if (!targets.TryGetValue(ab.name, out float deg)) continue;
            if (ab.dofCount == 0) continue;

            float rad = deg * Mathf.Deg2Rad;

            // Set PhysX reduced joint state immediately so Play Mode starts standing at Frame 0
            ab.jointPosition = new ArticulationReducedSpace(rad);
            ab.jointVelocity = new ArticulationReducedSpace(0f);
            ab.jointAcceleration = new ArticulationReducedSpace(0f);
            ab.jointForce = new ArticulationReducedSpace(0f);

            var drive = ab.xDrive;
            drive.stiffness = driveStiffness;
            drive.damping = driveDamping;
            drive.forceLimit = driveForceLimit;
            drive.target = deg;
            drive.targetVelocity = 0f;
            ab.xDrive = drive;
            ab.useGravity = false;

            applied++;
        }

        Physics.SyncTransforms();
        Debug.Log($"[Ur10eStartPose] Applied runtime standing pose to {applied}/6 UR10e joints.");
    }

    static ArticulationBody FindParentArticulationBody(ArticulationBody ab)
    {
        Transform p = ab.transform.parent;
        while (p != null)
        {
            var parentAb = p.GetComponent<ArticulationBody>();
            if (parentAb != null) return parentAb;
            p = p.parent;
        }
        return null;
    }

    void ApplyPoseToTransforms(bool zeroPose)
    {
        Transform searchRoot = robotRoot != null ? robotRoot : transform;
        var targets = TargetMap(zeroPose);

        var byName = new Dictionary<string, ArticulationBody>();
        foreach (var ab in searchRoot.GetComponentsInChildren<ArticulationBody>())
            if (targets.ContainsKey(ab.name)) byName[ab.name] = ab;

        int baked = 0;
        foreach (string linkName in OrderedLinks)
        {
            if (!byName.TryGetValue(linkName, out var ab)) continue;
            var parentAb = FindParentArticulationBody(ab);
            if (parentAb == null) continue;

            float deg = targets[linkName];

            #if UNITY_EDITOR
            Undo.RecordObject(ab, "Bake UR10e Start Pose");
            Undo.RecordObject(ab.transform, "Bake UR10e Start Pose");
            #endif

            // Critical: uncheck matchAnchors BEFORE moving Transform so the URDF 0-deg reference stays intact
            if (ab.matchAnchors)
                ab.matchAnchors = false;

            // Compute child world rotation & position strictly from the frozen URDF anchors
            Vector3 worldParentAnchorPos = parentAb.transform.TransformPoint(ab.parentAnchorPosition);
            Quaternion worldParentAnchorRot = parentAb.transform.rotation * ab.parentAnchorRotation;

            Quaternion worldChildAnchorRot = worldParentAnchorRot * Quaternion.AngleAxis(deg, Vector3.right);
            ab.transform.rotation = worldChildAnchorRot * Quaternion.Inverse(ab.anchorRotation);

            Vector3 worldChildAnchorPos = ab.transform.TransformPoint(ab.anchorPosition);
            ab.transform.position += (worldParentAnchorPos - worldChildAnchorPos);

            var drive = ab.xDrive;
            drive.stiffness = driveStiffness;
            drive.damping = driveDamping;
            drive.forceLimit = driveForceLimit;
            drive.target = deg;
            drive.targetVelocity = 0f;
            ab.xDrive = drive;
            ab.useGravity = false;

            #if UNITY_EDITOR
            EditorUtility.SetDirty(ab);
            EditorUtility.SetDirty(ab.transform);
            #endif

            baked++;
        }

        Physics.SyncTransforms();
        Debug.Log($"[Ur10eStartPose] Baked {(zeroPose ? "0-deg flat" : "standing")} pose into {baked}/6 UR10e links.");
    }

    [ContextMenu("Bake Standing Pose into Scene (Edit Mode)")]
    public void BakeStandingPoseInEditor()
    {
        if (Application.isPlaying)
        {
            Debug.LogWarning("[Ur10eStartPose] Exit Play Mode first, then run Bake Standing Pose so it saves to the scene.");
            return;
        }
        ApplyPoseToTransforms(zeroPose: false);
    }

    [ContextMenu("Reset to 0-deg URDF Pose (Edit Mode)")]
    public void ResetToFlatPoseInEditor()
    {
        if (Application.isPlaying)
        {
            Debug.LogWarning("[Ur10eStartPose] Exit Play Mode first to reset.");
            return;
        }
        ApplyPoseToTransforms(zeroPose: true);
    }
}