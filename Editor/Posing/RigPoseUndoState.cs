using System;
using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Editor
{
    // The Pose Tool's blend state for each solver: the incoming pose that IK blends with, and the pose the
    // tool last showed. Undo records it together with the joints, so undoing a pose also restores the
    // incoming pose it was blended from.
    internal sealed class RigPoseUndoState : ScriptableObject
    {
        [Serializable]
        private sealed class SolverPoses
        {
            public OpenIKSolverBase solver;
            public Transform[] transforms = Array.Empty<Transform>();
            public Pose[] incoming = Array.Empty<Pose>();
            public Pose[] last = Array.Empty<Pose>();
        }

        [SerializeField] private List<SolverPoses> solvers = new();

        internal void Clear()
        {
            solvers.Clear();
        }

        // Stores copies, so later edits to the caller's arrays only reach Undo through the next Save.
        internal void Save(OpenIKSolverBase solver, Transform[] transforms, Pose[] incoming, Pose[] last)
        {
            SolverPoses poses = Find(solver);
            if (poses == null)
            {
                poses = new SolverPoses { solver = solver };
                solvers.Add(poses);
            }
            poses.transforms = (Transform[])transforms.Clone();
            poses.incoming = (Pose[])incoming.Clone();
            poses.last = (Pose[])last.Clone();
        }

        internal bool TryLoad(OpenIKSolverBase solver, Transform transform, out Pose incoming, out Pose last)
        {
            incoming = default;
            last = default;
            SolverPoses poses = Find(solver);
            if (poses == null)
            {
                return false;
            }
            int index = Array.IndexOf(poses.transforms, transform);
            if (index < 0)
            {
                return false;
            }
            incoming = poses.incoming[index];
            last = poses.last[index];
            return true;
        }

        private SolverPoses Find(OpenIKSolverBase solver)
        {
            foreach (SolverPoses poses in solvers)
            {
                if (poses.solver == solver)
                {
                    return poses;
                }
            }
            return null;
        }
    }
}
