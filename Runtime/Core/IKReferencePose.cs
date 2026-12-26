using System;
using System.Collections.Generic;
using UnityEngine;

namespace OpenIK
{
    /// <summary>
    /// Stores a rig's reference pose: the local pose of this transform and every transform below it.
    /// </summary>
    [AddComponentMenu("OpenIK/OpenIK Reference Pose", 30)]
    [DisallowMultipleComponent]
    public sealed class IKReferencePose : MonoBehaviour
    {
        [SerializeField, HideInInspector] private Transform[] transforms = Array.Empty<Transform>();
        [SerializeField, HideInInspector] private Vector3[] localPositions = Array.Empty<Vector3>();
        [SerializeField, HideInInspector] private Quaternion[] localRotations = Array.Empty<Quaternion>();
        [SerializeField, HideInInspector] private Vector3[] localScales = Array.Empty<Vector3>();

        /// <summary>Number of transforms in the reference pose, including this transform.</summary>
        public int TransformCount => transforms.Length;

        internal IReadOnlyList<Transform> Transforms => transforms;

        /// <summary>Puts every captured transform back in the reference pose. Skips transforms that no longer exist.</summary>
        public void Apply()
        {
            for (int i = 0; i < transforms.Length; i++)
            {
                if (transforms[i] == null) continue;
                transforms[i].SetLocalPositionAndRotation(localPositions[i], localRotations[i]);
                transforms[i].localScale = localScales[i];
            }
        }

        /// <summary>Records the current local pose of this transform and all its descendants. Moves nothing.</summary>
        /// <remarks>Solvers read the reference pose when they initialize, so capturing in Play mode takes effect when they initialize again.</remarks>
        public void Capture()
        {
            transforms = GetComponentsInChildren<Transform>(true);
            localPositions = new Vector3[transforms.Length];
            localRotations = new Quaternion[transforms.Length];
            localScales = new Vector3[transforms.Length];
            for (int i = 0; i < transforms.Length; i++)
            {
                transforms[i].GetLocalPositionAndRotation(out localPositions[i], out localRotations[i]);
                localScales[i] = transforms[i].localScale;
            }
        }

        // Combines the saved local poses from joint up to, but not including, ancestor. The position is in
        // the ancestor's rotation frame, in world units at the ancestor's current scale. A null ancestor
        // gives the world pose. Returns false when a transform on the way is not in this reference pose, or
        // when joint is not below ancestor.
        // Each joint uses a linear search, which is fine because this only runs when a solver initializes.
        internal bool TryGetRelativePose(Transform joint, Transform ancestor, out Vector3 position, out Quaternion rotation)
        {
            position = Vector3.zero;
            rotation = Quaternion.identity;
            for (Transform current = joint; current != ancestor; current = current.parent)
            {
                int i = current != null ? Array.IndexOf(transforms, current) : -1;
                if (i < 0) return false;
                position = localPositions[i] + localRotations[i] * Vector3.Scale(localScales[i], position);
                rotation = localRotations[i] * rotation;
            }
            if (ancestor != null) position = Vector3.Scale(ancestor.lossyScale, position);
            return true;
        }
    }
}
