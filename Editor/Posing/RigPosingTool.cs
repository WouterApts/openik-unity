using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEngine;

namespace OpenIK.Editor
{
    /// <summary>
    /// Runs Pose Tool sessions: poses a rig in Edit mode with its own solvers and saves the pose as an
    /// AnimationClip. RigPosingWindow is the user interface for a session.
    /// </summary>
    public static class RigPosingTool
    {
        // Session state for one solver under the rig.
        private sealed class SolverEntry
        {
            public OpenIKSolverBase Solver;
            public RigPoseBindings Bindings;
            // Enabled for this posing session in the Solvers list. This is not the component's enabled state.
            public bool Enabled;
            // True when the latest SolvePreview call succeeded. LastSolution then tells whether it converged.
            public bool Solved;
            public bool NeedsSolve;
            // The chain layout, joint components, or Reference Pose changed, so the solver needs a rebuild before its next solve.
            public bool NeedsRebuild = true;
            public bool PreviewStarted;
            public IKReferencePose ReferencePose;
            public int ReferenceDirtyCount;
            // The solver and the components that configure it. A higher dirty count means an Inspector edit.
            public readonly List<(Object Component, int DirtyCount)> Settings = new();
            // Every chain as a null separator followed by each joint and its parent. A difference means a rebuild.
            public Transform[] Topology = System.Array.Empty<Transform>();
            // The joints and all their ancestors, put in the setup pose during a rebuild.
            public Transform[] SetupTransforms = System.Array.Empty<Transform>();
            // The joint component on each of PoseTransforms, or null, so adding or removing one counts as a settings change.
            public ConstrainedJoint[] Constraints = System.Array.Empty<ConstrainedJoint>();
            public MultiFABRIKJunctionMode[] Junctions = System.Array.Empty<MultiFABRIKJunctionMode>();
            // Targets and poles that get a selection button in the Scene view.
            public readonly List<(Transform Transform, bool IsPole)> Goals = new();
            // Transforms that trigger a solve when they move: the goals and the first joint of each chain.
            public readonly List<Transform> Inputs = new();
            public Pose[] LastInputs = System.Array.Empty<Pose>();
            // The joints the solver moves. IncomingPose and LastPose use the same indices.
            public Transform[] PoseTransforms = System.Array.Empty<Transform>();
            // The local pose IK starts from and blends with: the pose at session start, applied clips, and hand
            // edits. It never holds an IK result, so the shown pose depends only on this, the inputs, and the settings.
            public Pose[] IncomingPose = System.Array.Empty<Pose>();
            // The local pose the tool last showed. A joint that differs from it was edited by hand.
            public Pose[] LastPose = System.Array.Empty<Pose>();
            public float LastWeight;
        }

        // One row of the Solvers list in the Pose Tool window.
        internal readonly struct SolverRow
        {
            internal readonly OpenIKSolverBase Solver;
            internal readonly bool Enabled;
            // False when neither an adapter nor the built-in bindings handle the solver type.
            internal readonly bool Supported;
            // The latest solve did not meet the solver's tolerance.
            internal readonly bool NotConverged;

            internal SolverRow(OpenIKSolverBase solver, bool enabled, bool supported, bool notConverged)
            {
                Solver = solver;
                Enabled = enabled;
                Supported = supported;
                NotConverged = notConverged;
            }
        }

        private static GameObject _rig;
        private static Animator _animator;
        private static RigPoseUndoState _undoState;
        private static readonly List<SolverEntry> Entries = new();
        // The local pose of each rig transform when it was first seen, with its parent at that time.
        private static readonly Dictionary<Transform, (Transform Parent, Pose Pose)> SetupPose = new();
        private static bool _hierarchyChanged;
        private static int _undoGroup;
        private static AnimationClip _clip;
        private static bool _showsClip;
        private static readonly List<(System.Type Type, System.Action<OpenIKSolverBase, RigPoseBindings> Collect)> Adapters = new();

        /// <summary>The root of the rig being posed, or null when no session is active.</summary>
        public static GameObject Rig => _rig;

        // True when the rig has an Animator to sample, which saving and applying clips need.
        internal static bool CanUseClips => _animator != null;

        // The clip that Preview Clip shows and Apply Clip applies. Saving a pose also sets it.
        internal static AnimationClip Clip
        {
            get
            {
                return _clip;
            }
            set
            {
                if (value == _clip)
                {
                    return;
                }
                PreviewClip(false);
                _clip = value;
            }
        }

        internal static bool IsPreviewingClip => _showsClip;

        /// <summary>
        /// Registers the Pose Tool bindings for a solver type and its subclasses, replacing an earlier
        /// adapter for the same type. Adapters take priority over the built-in bindings.
        /// </summary>
        /// <typeparam name="T">The solver type the adapter handles.</typeparam>
        /// <param name="collect">
        /// Fills in the solver's RigPoseBindings. Called when posing starts and again when the solver's settings
        /// or the hierarchy change.
        /// </param>
        /// <exception cref="System.ArgumentNullException">Thrown when collect is null.</exception>
        /// <remarks>
        /// Register from an InitializeOnLoadMethod in an editor assembly. When adapters for several
        /// matching types exist, the most recently registered one is used.
        /// </remarks>
        public static void RegisterAdapter<T>(System.Action<T, RigPoseBindings> collect) where T : OpenIKSolverBase
        {
            if (collect == null)
            {
                throw new System.ArgumentNullException(nameof(collect));
            }
            UnregisterAdapter<T>();
            Adapters.Add((typeof(T), (solver, bindings) => collect((T)solver, bindings)));
        }

        /// <summary>
        /// Removes the adapter registered for this solver type. Its solvers then use another matching
        /// adapter, or the built-in bindings where they exist.
        /// </summary>
        /// <typeparam name="T">The solver type that was passed to RegisterAdapter.</typeparam>
        public static void UnregisterAdapter<T>() where T : OpenIKSolverBase
        {
            Adapters.RemoveAll(adapter => adapter.Type == typeof(T));
        }

        /// <summary>Finds the rig root to pose from a selected rig, joint, or solver.</summary>
        /// <param name="selected">A scene GameObject on the rig, such as the current selection.</param>
        /// <returns>
        /// The nearest GameObject with a Reference Pose. Otherwise the nearest Animator, if its hierarchy has
        /// solvers, or else the nearest ancestor with solvers on it or below it. Null when there is none, or
        /// when selected is null or an asset.
        /// </returns>
        public static GameObject FindRigRoot(GameObject selected)
        {
            if (selected == null || EditorUtility.IsPersistent(selected))
            {
                return null;
            }
            var reference = selected.GetComponentInParent<IKReferencePose>(true);
            if (reference != null)
            {
                return reference.gameObject;
            }
            var animator = selected.GetComponentInParent<Animator>(true);
            if (animator != null && animator.GetComponentInChildren<OpenIKSolverBase>(true) != null)
            {
                return animator.gameObject;
            }
            for (Transform current = selected.transform; current != null; current = current.parent)
            {
                if (current.GetComponentInChildren<OpenIKSolverBase>(true) != null)
                {
                    return current.gameObject;
                }
            }
            return null;
        }

        /// <summary>Starts a posing session for a rig. An active session for another rig ends first, as with Done.</summary>
        /// <param name="rig">The rig root, with at least one OpenIK solver on it or below it.</param>
        /// <remarks>
        /// Starting does not move the rig. An enabled solver first solves when one of its targets, poles, or
        /// first joints moves, or when its Inspector settings change. Aim solvers start disabled, so they do not
        /// turn the rig while you place what they aim. Nothing happens in Play mode or for an asset.
        /// </remarks>
        public static void Start(GameObject rig)
        {
            if (Application.isPlaying || rig == null || EditorUtility.IsPersistent(rig))
            {
                return;
            }
            if (_rig == rig)
            {
                return;
            }
            if (Entries.Count > 0)
            {
                Done();
            }
            OpenIKSolverBase[] solvers = rig.GetComponentsInChildren<OpenIKSolverBase>(true);
            if (solvers.Length == 0)
            {
                Debug.LogWarning($"[OpenIK] '{rig.name}' has no OpenIK solvers to pose with.", rig);
                return;
            }

            var entries = new List<SolverEntry>();
            foreach (OpenIKSolverBase solver in solvers)
            {
                RigPoseBindings bindings = GetBindings(solver);
                bool enabled = bindings != null && bindings.EnabledByDefault;
                var entry = new SolverEntry { Solver = solver, Enabled = enabled };
                RefreshBindings(entry);
                // Record the inputs now, so the first solve waits for an input or a setting to change.
                ReadInputs(entry);
                entry.NeedsSolve = false;
                entries.Add(entry);
            }
            Entries.AddRange(entries);
            _rig = rig;
            _animator = rig.GetComponentInChildren<Animator>(true);
            foreach (Transform transform in rig.GetComponentsInChildren<Transform>(true))
            {
                RememberSetupPose(transform);
            }
            PrepareUndoState();

            Undo.IncrementCurrentGroup();
            Undo.SetCurrentGroupName($"Pose {rig.name}");
            _undoGroup = Undo.GetCurrentGroup();

            _hierarchyChanged = false;
            EditorApplication.update += Update;
            EditorApplication.hierarchyChanged += OnHierarchyChanged;
            SceneView.duringSceneGui += OnSceneGUI;
            Undo.undoRedoPerformed += RefreshInputs;
            EditorApplication.playModeStateChanged += OnPlayModeChanged;
            AssemblyReloadEvents.beforeAssemblyReload += Done;
            EditorApplication.quitting += Done;
            SceneView.RepaintAll();
        }

        /// <summary>Ends the posing session and keeps the pose. The session's scene changes become one Undo step.</summary>
        public static void Done()
        {
            if (Entries.Count == 0)
            {
                return;
            }
            Undo.FlushUndoRecordObjects();
            End();
            Undo.CollapseUndoOperations(_undoGroup);
        }

        /// <summary>
        /// Ends the posing session and reverts every scene change made since it started. Redo cannot bring
        /// the changes back. Saved clips stay.
        /// </summary>
        public static void Cancel()
        {
            if (Entries.Count == 0)
            {
                return;
            }
            Undo.FlushUndoRecordObjects();
            End();
            Undo.RevertAllDownToGroup(_undoGroup);
        }

        // Solves each enabled solver at most once per editor update, after its inputs, Weight, or settings changed.
        internal static void Update()
        {
            if (_rig == null)
            {
                End();
                return;
            }
            if (_showsClip)
            {
                SampleClip();
                return;
            }

            foreach (SolverEntry entry in Entries)
            {
                if (entry.Solver == null)
                {
                    continue;
                }
                bool settingsChanged = SettingsChanged(entry);
                if (settingsChanged || _hierarchyChanged)
                {
                    bool bindingsChanged = RefreshBindings(entry);
                    entry.NeedsSolve |= settingsChanged || bindingsChanged;
                }
                if (!entry.Enabled)
                {
                    continue;
                }
                bool weightChanged = entry.Solver.Weight != entry.LastWeight;
                bool inputsMoved = InputsMoved(entry);
                entry.NeedsSolve |= weightChanged || inputsMoved;
                if (!entry.NeedsSolve || entry.Bindings == null)
                {
                    continue;
                }

                Evaluate(entry);
                SceneView.RepaintAll();
            }
            _hierarchyChanged = false;
        }

        // Solves from the incoming pose and blends the result with it at the solver's Weight. The same
        // incoming pose, inputs, and settings always give the same pose, at every weight.
        private static void Evaluate(SolverEntry entry)
        {
            entry.NeedsSolve = false;
            RecordUndo(entry);
            TakeHandEditsAsIncoming(entry);
            bool ready = PreparePreview(entry);
            if (ready)
            {
                Pose[] shownPose = ReadLocalPose(entry.PoseTransforms);
                entry.Solved = SolveFromIncomingPose(entry);
                if (entry.Solved)
                {
                    entry.Solver.SnapToSolution();
                }
                else
                {
                    WriteLocalPose(entry.PoseTransforms, shownPose);
                }
            }
            else
            {
                entry.Solved = false;
            }
            ReadPose(entry, false);
            SaveUndoState(entry);
            // A solver can move its own inputs, so read them after the solve to avoid solving again.
            ReadInputs(entry);
            ReadSettings(entry);
        }

        // Fills rows with the session's solvers, in the order the window lists them.
        internal static void GetSolverRows(List<SolverRow> rows)
        {
            rows.Clear();
            foreach (SolverEntry entry in Entries)
            {
                if (entry.Solver == null)
                {
                    continue;
                }
                bool supported = entry.Bindings != null;
                bool notConverged = entry.Solved && !entry.Solver.LastSolution.Converged;
                rows.Add(new SolverRow(entry.Solver, entry.Enabled, supported, notConverged));
            }
        }

        // Enables or disables a solver for this posing session.
        internal static void SetSolverEnabled(OpenIKSolverBase solver, bool enabled)
        {
            SolverEntry entry = Entries.Find(item => item.Solver == solver);
            if (entry == null || entry.Enabled == enabled)
            {
                return;
            }
            entry.Enabled = enabled;
            if (enabled)
            {
                // As at session start, an enabled solver waits for an input or a setting to change.
                RefreshBindings(entry);
                ReadInputs(entry);
                entry.NeedsSolve = false;
            }
            // The Scene view draws goal buttons and joints for enabled solvers only. Repaint it now, not on the next mouse move.
            SceneView.RepaintAll();
        }

        // Solves an enabled solver on the next update, as if one of its inputs had moved.
        internal static void SolveNow(OpenIKSolverBase solver)
        {
            SolverEntry entry = Entries.Find(item => item.Solver == solver);
            if (entry == null || !entry.Enabled || _showsClip)
            {
                return;
            }
            entry.NeedsSolve = true;
        }

        private static void OnHierarchyChanged()
        {
            _hierarchyChanged = true;
        }

        private static void End()
        {
            PreviewClip(false);
            EditorApplication.update -= Update;
            EditorApplication.hierarchyChanged -= OnHierarchyChanged;
            SceneView.duringSceneGui -= OnSceneGUI;
            Undo.undoRedoPerformed -= RefreshInputs;
            EditorApplication.playModeStateChanged -= OnPlayModeChanged;
            AssemblyReloadEvents.beforeAssemblyReload -= Done;
            EditorApplication.quitting -= Done;
            _rig = null;
            _animator = null;
            _clip = null;
            foreach (SolverEntry entry in Entries)
            {
                if (entry.PreviewStarted && entry.Solver != null)
                {
                    entry.Solver.EndPreview();
                }
            }
            Entries.Clear();
            SetupPose.Clear();
            SceneView.RepaintAll();
        }

        private static void OnPlayModeChanged(PlayModeStateChange change)
        {
            if (change == PlayModeStateChange.ExitingEditMode)
            {
                Done();
            }
        }

        // Returns null for a solver type with neither an adapter nor built-in bindings. Targets and poles are
        // the goals you move. The first joint is an input too, so a chain follows when you turn a joint
        // above it, such as the chest above an arm.
        internal static RigPoseBindings GetBindings(OpenIKSolverBase solver)
        {
            var bindings = new RigPoseBindings();
            for (int i = Adapters.Count - 1; i >= 0; i--)
            {
                if (Adapters[i].Type.IsInstanceOfType(solver))
                {
                    Adapters[i].Collect(solver, bindings);
                    return bindings;
                }
            }

            var chainSolver = solver as SingleChainSolverBase;
            var aim = solver as AimIKSolver;
            var tree = solver as MultiFABRIKSolver;
            if (chainSolver != null)
            {
                bindings.Targets.Add(chainSolver.Target);
                bindings.Poles.AddRange(chainSolver.Poles.Select(pole => pole.Target));
                AddChain(chainSolver.ChainJoints);
            }
            else if (aim != null)
            {
                bindings.Targets.Add(aim.Target);
                bindings.Poles.Add(aim.PoleTarget);
                AddChain(aim.Joints.Select(joint => joint?.transform).ToList());
                bindings.EnabledByDefault = false;
            }
            else if (tree != null)
            {
                foreach (MultiFABRIKChain chain in ConfiguredChains(tree))
                {
                    if (chain == null)
                    {
                        continue;
                    }
                    bindings.Targets.Add(chain.Target);
                    bindings.Poles.AddRange(chain.Poles.Select(pole => pole.Target));
                    AddChain(chain.Joints);
                }
            }
            else
            {
                return null;
            }
            return bindings;

            void AddChain(IReadOnlyList<Transform> joints)
            {
                bindings.Joints.AddRange(joints);
                if (joints.Count == 0)
                {
                    return;
                }
                bindings.Chains.Add(joints.ToArray());
                bindings.Inputs.Add(joints[0]);
                bindings.Ends.Add(joints[^1]);
            }
        }

        // An Inspector edit raises a component's dirty count. Adding or removing a joint component also counts.
        private static bool SettingsChanged(SolverEntry entry)
        {
            for (int i = 0; i < entry.PoseTransforms.Length; i++)
            {
                Transform joint = entry.PoseTransforms[i];
                if (joint == null || joint.GetComponent<ConstrainedJoint>() != entry.Constraints[i])
                {
                    return true;
                }
            }
            foreach ((Object component, int dirtyCount) in entry.Settings)
            {
                if (component == null || EditorUtility.GetDirtyCount(component) != dirtyCount)
                {
                    return true;
                }
            }
            return false;
        }

        private static void ReadSettings(SolverEntry entry)
        {
            for (int i = 0; i < entry.Settings.Count; i++)
            {
                Object component = entry.Settings[i].Component;
                int dirtyCount = 0;
                if (component != null)
                {
                    dirtyCount = EditorUtility.GetDirtyCount(component);
                }
                entry.Settings[i] = (component, dirtyCount);
            }
        }

        // Reads the solver's current bindings and returns true when its goals, inputs, or settings changed.
        // Joints that were already bound keep their incoming and last pose.
        private static bool RefreshBindings(SolverEntry entry)
        {
            RigPoseBindings bindings = GetBindings(entry.Solver);
            if (bindings == null)
            {
                entry.Bindings = null;
                return false;
            }

            var goals = bindings.Targets.Where(t => t != null).Select(t => (Transform: t, IsPole: false))
                .Concat(bindings.Poles.Where(t => t != null).Select(t => (Transform: t, IsPole: true))).ToList();
            Transform[] inputs = bindings.Inputs.Concat(goals.Select(goal => goal.Transform)).Where(t => t != null).Distinct().ToArray();
            Transform[] joints = bindings.Joints.Where(t => t != null).Distinct().ToArray();
            ConstrainedJoint[] constraints = joints.Select(joint => joint.GetComponent<ConstrainedJoint>()).ToArray();
            var topology = new List<Transform>();
            foreach (IReadOnlyList<Transform> chain in bindings.Chains)
            {
                topology.Add(null);
                foreach (Transform joint in chain)
                {
                    topology.Add(joint);
                    Transform parent = null;
                    if (joint != null)
                    {
                        parent = joint.parent;
                    }
                    topology.Add(parent);
                }
            }

            var settings = new List<Object> { entry.Solver };
            foreach (ConstrainedJoint constraint in constraints)
            {
                if (constraint != null)
                {
                    settings.Add(constraint);
                }
            }
            IKReferencePose reference = entry.Solver.ReferencePose;
            int referenceDirtyCount = 0;
            if (reference != null)
            {
                settings.Add(reference);
                referenceDirtyCount = EditorUtility.GetDirtyCount(reference);
            }
            var junctions = new List<MultiFABRIKJunctionMode>();
            var tree = entry.Solver as MultiFABRIKSolver;
            if (tree != null)
            {
                foreach (MultiFABRIKChain chain in ConfiguredChains(tree))
                {
                    if (chain != null)
                    {
                        settings.Add(chain);
                        junctions.Add(chain.Junction);
                    }
                }
            }

            bool topologyChanged = !entry.Topology.SequenceEqual(topology)
                || !entry.PoseTransforms.SequenceEqual(joints) || !entry.Junctions.SequenceEqual(junctions);
            var previousChains = entry.Settings.Select(item => item.Component).OfType<MultiFABRIKChain>();
            bool chainsChanged = !previousChains.SequenceEqual(settings.OfType<MultiFABRIKChain>());
            bool referenceChanged = entry.ReferencePose != reference || entry.ReferenceDirtyCount != referenceDirtyCount;
            bool constraintsChanged = !entry.Constraints.SequenceEqual(constraints);
            bool changed = topologyChanged || referenceChanged || !entry.Inputs.SequenceEqual(inputs)
                || !entry.Goals.SequenceEqual(goals) || !entry.Settings.Select(item => item.Component).SequenceEqual(settings);
            entry.NeedsRebuild |= topologyChanged || referenceChanged || constraintsChanged || chainsChanged;
            entry.NeedsSolve |= changed;

            var incoming = new Pose[joints.Length];
            var last = new Pose[joints.Length];
            var setupTransforms = new HashSet<Transform>();
            for (int i = 0; i < joints.Length; i++)
            {
                int previous = System.Array.IndexOf(entry.PoseTransforms, joints[i]);
                if (previous >= 0)
                {
                    incoming[i] = entry.IncomingPose[previous];
                    last[i] = entry.LastPose[previous];
                }
                else
                {
                    joints[i].GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
                    incoming[i] = new Pose(position, rotation);
                    last[i] = incoming[i];
                }
                for (Transform parent = joints[i]; parent != null; parent = parent.parent)
                {
                    if (!setupTransforms.Add(parent))
                    {
                        break;
                    }
                    RememberSetupPose(parent);
                }
            }

            entry.Bindings = bindings;
            entry.Goals.Clear();
            entry.Goals.AddRange(goals);
            entry.Inputs.Clear();
            entry.Inputs.AddRange(inputs);
            entry.PoseTransforms = joints;
            entry.IncomingPose = incoming;
            entry.LastPose = last;
            entry.Topology = topology.ToArray();
            entry.SetupTransforms = setupTransforms.ToArray();
            entry.Constraints = constraints;
            entry.Junctions = junctions.ToArray();
            entry.ReferencePose = reference;
            entry.ReferenceDirtyCount = referenceDirtyCount;
            entry.Settings.Clear();
            entry.Settings.AddRange(settings.Select(component => (component, EditorUtility.GetDirtyCount(component))));
            return changed;
        }

        // The Chains property holds the chains from the last initialization. Inspector edits need the configured list.
        private static List<MultiFABRIKChain> ConfiguredChains(MultiFABRIKSolver solver)
        {
            var chains = new List<MultiFABRIKChain>();
            solver.CollectChains(chains, null);
            return chains;
        }

        // Keeps the first pose seen for a transform, and takes a new one after it moves to another parent.
        private static void RememberSetupPose(Transform transform)
        {
            if (SetupPose.TryGetValue(transform, out var saved) && saved.Parent == transform.parent)
            {
                return;
            }
            transform.GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
            SetupPose[transform] = (transform.parent, new Pose(position, rotation));
        }

        // Rebuilds the solver with BeginPreview when NeedsRebuild is set. Returns false when the rebuild fails.
        private static bool PreparePreview(SolverEntry entry)
        {
            if (!entry.NeedsRebuild)
            {
                return true;
            }
            entry.PreviewStarted = true;
            if (entry.ReferencePose != null)
            {
                bool initialized = entry.Solver.BeginPreview();
                entry.NeedsRebuild = !initialized;
                return initialized;
            }

            // Without a Reference Pose, a rebuild measures joint limits and segments from the current pose.
            // Rebuild from the setup pose, so the IK pose on screen does not become that pose.
            Pose[] current = ReadLocalPose(entry.SetupTransforms);
            try
            {
                foreach (Transform transform in entry.SetupTransforms)
                {
                    if (transform != null)
                    {
                        Pose pose = SetupPose[transform].Pose;
                        transform.SetLocalPositionAndRotation(pose.position, pose.rotation);
                    }
                }
                bool initialized = entry.Solver.BeginPreview();
                entry.NeedsRebuild = !initialized;
                return initialized;
            }
            finally
            {
                WriteLocalPose(entry.SetupTransforms, current);
            }
        }

        private static Pose[] ReadLocalPose(Transform[] transforms)
        {
            var poses = new Pose[transforms.Length];
            for (int i = 0; i < transforms.Length; i++)
            {
                if (transforms[i] != null)
                {
                    transforms[i].GetLocalPositionAndRotation(out poses[i].position, out poses[i].rotation);
                }
            }
            return poses;
        }

        private static void WriteLocalPose(Transform[] transforms, Pose[] poses)
        {
            for (int i = 0; i < transforms.Length; i++)
            {
                if (transforms[i] != null)
                {
                    transforms[i].SetLocalPositionAndRotation(poses[i].position, poses[i].rotation);
                }
            }
        }

        private static bool InputsMoved(SolverEntry entry)
        {
            if (entry.LastInputs.Length != entry.Inputs.Count)
            {
                return true;
            }
            for (int i = 0; i < entry.Inputs.Count; i++)
            {
                Transform input = entry.Inputs[i];
                if (input == null)
                {
                    continue;
                }
                Pose last = entry.LastInputs[i];
                bool moved = (input.position - last.position).sqrMagnitude > 1e-10f;
                bool turned = Quaternion.Angle(input.rotation, last.rotation) > 1e-3f;
                if (moved || turned)
                {
                    return true;
                }
            }
            return false;
        }

        // A joint that no longer has the pose the tool last showed was moved by hand, or by another solver.
        // Its new pose becomes part of the incoming pose.
        private static void TakeHandEditsAsIncoming(SolverEntry entry)
        {
            for (int i = 0; i < entry.PoseTransforms.Length; i++)
            {
                Transform joint = entry.PoseTransforms[i];
                if (joint == null)
                {
                    continue;
                }
                joint.GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
                bool edited = (position - entry.LastPose[i].position).sqrMagnitude > 1e-10f
                    || Quaternion.Angle(rotation, entry.LastPose[i].rotation) > 1e-3f;
                if (edited)
                {
                    entry.IncomingPose[i] = new Pose(position, rotation);
                }
            }
        }

        // Leaves the joints in the incoming pose, so SnapToSolution blends with it.
        private static bool SolveFromIncomingPose(SolverEntry entry)
        {
            WriteLocalPose(entry.PoseTransforms, entry.IncomingPose);
            return entry.Solver.SolvePreview();
        }

        private static void PrepareUndoState()
        {
            if (_undoState == null)
            {
                // The undo state object survives script reloads, so reuse an existing one before creating another.
                RigPoseUndoState[] existing = Resources.FindObjectsOfTypeAll<RigPoseUndoState>();
                if (existing.Length > 0)
                {
                    _undoState = existing[0];
                }
                else
                {
                    _undoState = ScriptableObject.CreateInstance<RigPoseUndoState>();
                    _undoState.hideFlags = HideFlags.HideAndDontSave;
                }
            }
            _undoState.Clear();
            foreach (SolverEntry entry in Entries)
            {
                SaveUndoState(entry);
            }
        }

        // Records the joints and the blend state in the same Undo step.
        private static void RecordUndo(SolverEntry entry)
        {
            var objects = new Object[entry.PoseTransforms.Length + 1];
            entry.PoseTransforms.CopyTo(objects, 0);
            objects[^1] = _undoState;
            Undo.RecordObjects(objects, Undo.GetCurrentGroupName());
        }

        private static void SaveUndoState(SolverEntry entry)
        {
            _undoState.Save(entry.Solver, entry.PoseTransforms, entry.IncomingPose, entry.LastPose);
        }

        // Reads the blend state that Undo or Redo restored along with the joints.
        private static void LoadUndoState(SolverEntry entry)
        {
            for (int i = 0; i < entry.PoseTransforms.Length; i++)
            {
                Transform joint = entry.PoseTransforms[i];
                if (joint == null)
                {
                    continue;
                }
                bool found = _undoState.TryLoad(entry.Solver, joint, out Pose incoming, out Pose last);
                if (found)
                {
                    entry.IncomingPose[i] = incoming;
                    entry.LastPose[i] = last;
                }
                else
                {
                    joint.GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
                    entry.IncomingPose[i] = new Pose(position, rotation);
                    entry.LastPose[i] = entry.IncomingPose[i];
                }
            }
        }

        // Stores the joints' current pose as the last shown pose, and with captureIncoming as the incoming pose too.
        private static void ReadPose(SolverEntry entry, bool captureIncoming)
        {
            for (int i = 0; i < entry.PoseTransforms.Length; i++)
            {
                Transform joint = entry.PoseTransforms[i];
                if (joint == null)
                {
                    continue;
                }
                joint.GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
                entry.LastPose[i] = new Pose(position, rotation);
                if (captureIncoming)
                {
                    entry.IncomingPose[i] = entry.LastPose[i];
                }
            }
        }

        // Records the Weight and input poses that the next Update compares against.
        private static void ReadInputs(SolverEntry entry)
        {
            if (entry.Solver != null)
            {
                entry.LastWeight = entry.Solver.Weight;
            }
            var inputPoses = new Pose[entry.Inputs.Count];
            for (int i = 0; i < entry.Inputs.Count; i++)
            {
                Transform input = entry.Inputs[i];
                if (input != null)
                {
                    inputPoses[i] = new Pose(input.position, input.rotation);
                }
            }
            entry.LastInputs = inputPoses;
        }

        private static void RefreshInputs()
        {
            RefreshInputs(false);
        }

        // Brings every entry up to date after Undo, Redo, or Apply Clip changed the joints, without moving them.
        private static void RefreshInputs(bool appliedClip)
        {
            foreach (SolverEntry entry in Entries)
            {
                if (entry.Solver == null)
                {
                    continue;
                }
                RefreshBindings(entry);
                ReadInputs(entry);
                if (appliedClip)
                {
                    // The clip pose becomes the incoming pose. ApplyClip recorded the blend state for Undo.
                    ReadPose(entry, true);
                    SaveUndoState(entry);
                }
                else
                {
                    LoadUndoState(entry);
                }
                // Undo and clip application restore transforms, but not the cached solve result.
                // Refresh that result without applying it or moving the restored pose.
                if (entry.Solved)
                {
                    entry.Solved = false;
                    if (entry.Enabled)
                    {
                        bool ready = PreparePreview(entry);
                        if (ready)
                        {
                            Pose[] shownPose = ReadLocalPose(entry.PoseTransforms);
                            entry.Solved = SolveFromIncomingPose(entry);
                            WriteLocalPose(entry.PoseTransforms, shownPose);
                        }
                    }
                }
                entry.NeedsSolve = false;
                ReadSettings(entry);
            }
            _hierarchyChanged = false;
        }

        // The transforms a clip stores besides Humanoid muscles: every solver joint, and everything below each
        // chain's end joint, such as fingers or a held weapon.
        internal static IEnumerable<Transform> ClipTransforms()
        {
            var transforms = new HashSet<Transform>();
            foreach (SolverEntry entry in Entries)
            {
                if (entry.Solver == null || entry.Bindings == null)
                {
                    continue;
                }
                transforms.UnionWith(entry.Bindings.Joints);
                foreach (Transform end in entry.Bindings.Ends)
                {
                    if (end != null)
                    {
                        transforms.UnionWith(end.GetComponentsInChildren<Transform>(true));
                    }
                }
            }
            transforms.Remove(null);
            return transforms;
        }

        // Saves the current pose to a clip at path, and makes it the current Clip. Returns null when the rig
        // has no Animator.
        internal static AnimationClip SaveClip(string path)
        {
            if (_animator == null)
            {
                return null;
            }
            Dictionary<EditorCurveBinding, float> pose = PoseClipWriter.Sample(_animator, ClipTransforms());
            _clip = PoseClipWriter.Save(path, pose);
            return _clip;
        }

        // Writes the clip's pose to the rig with Undo. Animation mode samples the clip, which also handles
        // Humanoid muscles, and restores the rig when it stops, so the sampled pose is read first.
        internal static void ApplyClip(AnimationClip clip)
        {
            if (clip == null || _animator == null)
            {
                return;
            }
            PreviewClip(false);
            _clip = clip;
            Transform root = _animator.transform;
            Transform[] transforms = root.GetComponentsInChildren<Transform>(true).Where(t => t != root).ToArray();
            var poses = new Pose[transforms.Length];
            AnimationMode.StartAnimationMode();
            AnimationMode.BeginSampling();
            AnimationMode.SampleAnimationClip(_animator.gameObject, _clip, 0f);
            AnimationMode.EndSampling();
            for (int i = 0; i < transforms.Length; i++)
            {
                transforms[i].GetLocalPositionAndRotation(out poses[i].position, out poses[i].rotation);
            }
            AnimationMode.StopAnimationMode();

            var recorded = new List<Object>(transforms);
            recorded.Add(_undoState);
            Undo.RecordObjects(recorded.ToArray(), $"Apply {_clip.name}");
            for (int i = 0; i < transforms.Length; i++)
            {
                transforms[i].SetLocalPositionAndRotation(poses[i].position, poses[i].rotation);
            }
            // Keep the applied pose until the next input or Inspector edit.
            RefreshInputs(true);
            SceneView.RepaintAll();
        }

        // Shows the clip on the rig, so you can compare it with the posed rig.
        // Animation mode restores the posed transforms when it stops.
        internal static void PreviewClip(bool show)
        {
            if (show == _showsClip)
            {
                return;
            }
            bool canShow = _clip != null && _animator != null;
            if (show && !canShow)
            {
                return;
            }
            _showsClip = show;
            if (show)
            {
                AnimationMode.StartAnimationMode();
            }
            else if (AnimationMode.InAnimationMode())
            {
                AnimationMode.StopAnimationMode();
            }
            SceneView.RepaintAll();
        }

        private static void SampleClip()
        {
            if (_clip == null || _animator == null)
            {
                PreviewClip(false);
                return;
            }
            AnimationMode.BeginSampling();
            AnimationMode.SampleAnimationClip(_animator.gameObject, _clip, 0f);
            AnimationMode.EndSampling();
        }

        private static void OnSceneGUI(SceneView view)
        {
            if (_rig == null)
            {
                return;
            }
            bool showJoints = OpenIKPreferences.PoseToolShowJoints.Value;
            if (showJoints && Event.current.type == EventType.Repaint)
            {
                DrawJoints();
            }
            DrawGoalButtons();
        }

        // Draws the chains of every enabled solver the same way as the solver gizmos.
        private static void DrawJoints()
        {
            foreach (SolverEntry entry in Entries)
            {
                if (!entry.Enabled || entry.Solver == null || entry.Bindings == null)
                {
                    continue;
                }
                foreach (IReadOnlyList<Transform> chain in entry.Bindings.Chains)
                {
                    SolverGizmos.DrawChain(chain);
                }
            }
        }

        private static void DrawGoalButtons()
        {
            if (_showsClip)
            {
                return;
            }
            foreach (SolverEntry entry in Entries)
            {
                if (!entry.Enabled || entry.Solver == null)
                {
                    continue;
                }
                foreach ((Transform goal, bool isPole) in entry.Goals)
                {
                    if (goal == null || Selection.Contains(goal.gameObject))
                    {
                        continue;
                    }
                    float size = HandleUtility.GetHandleSize(goal.position) * 0.08f;
                    bool clicked;
                    if (isPole)
                    {
                        Handles.color = OpenIKPreferences.PoleColor.Value;
                        clicked = Handles.Button(goal.position, Quaternion.identity, size, size * 1.2f, Handles.CubeHandleCap);
                    }
                    else
                    {
                        Handles.color = OpenIKPreferences.TargetColor.Value;
                        clicked = Handles.Button(goal.position, Quaternion.identity, size, size * 1.2f, Handles.SphereHandleCap);
                    }
                    if (clicked)
                    {
                        Selection.activeTransform = goal;
                    }
                }
            }
        }
    }
}
