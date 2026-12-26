using System.Collections.Generic;
using UnityEditor;
using UnityEngine;

namespace OpenIK.Editor.Timeline
{
    // The solvers a preview runs, the joints they move, and the pose those joints start from.
    internal sealed class TimelinePreviewRig
    {
        private static readonly string[] TransformProperties =
        {
            "m_LocalPosition.x", "m_LocalPosition.y", "m_LocalPosition.z",
            "m_LocalRotation.x", "m_LocalRotation.y", "m_LocalRotation.z", "m_LocalRotation.w"
        };

        private readonly List<OpenIKSolverBase> _solvers = new();
        private readonly List<string> _skipped = new();
        private readonly Transform[] _joints;
        private readonly Vector3[] _startPositions;
        private readonly Quaternion[] _startRotations;

        internal IReadOnlyList<OpenIKSolverBase> Solvers => _solvers;
        internal IReadOnlyList<string> Skipped => _skipped;
        internal IReadOnlyList<Transform> Joints => _joints;

        // Reads the rig from solvers and takes the current pose as the start pose.
        internal TimelinePreviewRig(IEnumerable<OpenIKSolverBase> solvers, IEnumerable<LegGrounder> grounders)
        {
            var groundedSolvers = new HashSet<OpenIKSolverBase>();
            foreach (LegGrounder grounder in grounders)
            {
                foreach (LegGrounder.Leg leg in grounder.Legs)
                {
                    if (leg.solver != null)
                    {
                        groundedSolvers.Add(leg.solver);
                    }
                }
            }

            foreach (OpenIKSolverBase solver in solvers)
            {
                if (solver.UpdateMode == UpdateMode.Manual || solver.ApplyMode == ApplyMode.Manual)
                {
                    _skipped.Add($"{solver.name} (Manual mode)");
                }
                else if (groundedSolvers.Contains(solver))
                {
                    _skipped.Add($"{solver.name} (Leg Grounder)");
                }
                else if (!solver.BeginPreview())
                {
                    _skipped.Add($"{solver.name} (invalid setup)");
                }
                else
                {
                    _solvers.Add(solver);
                }
            }

            _solvers.Sort(CompareRunOrder);

            var joints = new List<Transform>();
            var seen = new HashSet<Transform>();
            foreach (OpenIKSolverBase solver in _solvers)
            {
                foreach (SolverJoint joint in solver.Chain.Joints)
                {
                    if (seen.Add(joint.Transform))
                    {
                        joints.Add(joint.Transform);
                    }
                }
            }

            _joints = joints.ToArray();
            _startPositions = new Vector3[_joints.Length];
            _startRotations = new Quaternion[_joints.Length];
            ReadStartPose();

            // Only the joint list was needed. RestartSolvers builds the chains a simulation runs on.
            EndSolvers();
        }

        // Finds every solver in the open scenes, including ones a Timeline can activate later.
        internal static TimelinePreviewRig FromOpenScenes()
        {
#if UNITY_6000_4_OR_NEWER
            OpenIKSolverBase[] solvers = Object.FindObjectsByType<OpenIKSolverBase>(FindObjectsInactive.Include);
            LegGrounder[] grounders = Object.FindObjectsByType<LegGrounder>(FindObjectsInactive.Include);
#else
            OpenIKSolverBase[] solvers = Object.FindObjectsByType<OpenIKSolverBase>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            LegGrounder[] grounders = Object.FindObjectsByType<LegGrounder>(FindObjectsInactive.Include, FindObjectsSortMode.None);
#endif
            return new TimelinePreviewRig(solvers, grounders);
        }

        // Keeps the start pose current. Only valid while no preview has written the joints.
        internal void ReadStartPose()
        {
            for (int i = 0; i < _joints.Length; i++)
            {
                if (_joints[i] != null)
                {
                    _joints[i].GetLocalPositionAndRotation(out _startPositions[i], out _startRotations[i]);
                }
            }
        }

        // Takes the start pose of every joint both rigs share.
        internal void CopyStartPose(TimelinePreviewRig other)
        {
            for (int i = 0; i < _joints.Length; i++)
            {
                int index = System.Array.IndexOf(other._joints, _joints[i]);
                if (index >= 0)
                {
                    _startPositions[i] = other._startPositions[index];
                    _startRotations[i] = other._startRotations[index];
                }
            }
        }

        internal void WriteStartPose()
        {
            for (int i = 0; i < _joints.Length; i++)
            {
                if (_joints[i] != null)
                {
                    _joints[i].SetLocalPositionAndRotation(_startPositions[i], _startRotations[i]);
                }
            }
        }

        // Rebuilds each chain from the start pose, so the next simulation starts clean.
        internal void RestartSolvers()
        {
            WriteStartPose();
            foreach (OpenIKSolverBase solver in _solvers)
            {
                if (solver != null)
                {
                    solver.BeginPreview();
                }
            }
        }

        internal void EndSolvers()
        {
            foreach (OpenIKSolverBase solver in _solvers)
            {
                if (solver != null)
                {
                    solver.EndPreview();
                }
            }
        }

        // Registers the joints with animation mode, which restores them when it stops and keeps preview
        // values out of saved scenes. Timeline restarts animation mode when recording, which clears this.
        internal void RegisterJoints()
        {
            if (_joints.Length == 0 || _joints[0] == null || AnimationMode.IsPropertyAnimated(_joints[0], TransformProperties[0]))
            {
                return;
            }

            foreach (Transform joint in _joints)
            {
                if (joint == null)
                {
                    continue;
                }

                foreach (string property in TransformProperties)
                {
                    EditorCurveBinding binding = EditorCurveBinding.FloatCurve("", typeof(Transform), property);
                    AnimationMode.AddEditorCurveBinding(joint.gameObject, binding);
                }
            }
        }

        // Script execution order first, then chains that start higher in the hierarchy, so a spine
        // solves before the arms it carries.
        private static int CompareRunOrder(OpenIKSolverBase a, OpenIKSolverBase b)
        {
            int order = GetExecutionOrder(a).CompareTo(GetExecutionOrder(b));
            if (order != 0)
            {
                return order;
            }

            return GetRootDepth(a).CompareTo(GetRootDepth(b));
        }

        private static int GetExecutionOrder(OpenIKSolverBase solver)
        {
            MonoScript script = MonoScript.FromMonoBehaviour(solver);
            return MonoImporter.GetExecutionOrder(script);
        }

        private static int GetRootDepth(OpenIKSolverBase solver)
        {
            int depth = 0;
            Transform current = solver.Chain.Joints[0].Transform;
            while (current != null)
            {
                depth++;
                current = current.parent;
            }

            return depth;
        }
    }
}
