using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Serialization;

namespace OpenIK
{
    /// <summary>Selects whether a solver writes each solution to the chain's transforms.</summary>
    public enum ApplyMode
    {
        /// <summary>Apply every solution to the transforms, moving speed-limited joints at their capped speed.</summary>
        Automatic,

        /// <summary>
        /// Only solve. Read <see cref="OpenIKSolverBase.LastSolution"/>, or call
        /// <see cref="OpenIKSolverBase.Apply"/> to write it to the transforms.
        /// </summary>
        Manual
    }

    /// <summary>Selects when a solver runs.</summary>
    public enum UpdateMode
    {
        // Explicit values keep saved scenes stable; declaration order sets the Inspector order.

        /// <summary>Step the solver every frame in LateUpdate with scaled delta time.</summary>
        LateUpdate = 0,

        /// <summary>
        /// Step the solver in FixedUpdate with the fixed time step, in sync with physics. With
        /// <see cref="OpenIKSolverBase.Interpolate"/> on, the chain moves smoothly between fixed steps.
        /// </summary>
        FixedUpdate = 2,

        /// <summary>
        /// Never step automatically. Call <see cref="OpenIKSolverBase.Step"/>, or
        /// <see cref="OpenIKSolverBase.Solve"/> and <see cref="OpenIKSolverBase.Apply"/>, from your own code.
        /// </summary>
        Manual = 1
    }

    /// <summary>The target's world-space pose, captured once at the start of a solve.</summary>
    public readonly struct IKGoal
    {
        /// <summary>World-space position the end effector moves toward.</summary>
        public readonly Vector3 Position;

        /// <summary>World-space rotation, used by solvers with an orientation objective.</summary>
        public readonly Quaternion Rotation;

        public IKGoal(Vector3 position, Quaternion rotation)
        {
            Position = position;
            Rotation = rotation;
        }

        /// <summary>The goal's forward axis (+Z) in world space.</summary>
        public Vector3 Forward => Rotation * Vector3.forward;
    }

    /// <summary>What a solver's SolveChain returns.</summary>
    public readonly struct SolveResult
    {
        /// <summary>Number of iterations the solver ran.</summary>
        public readonly int Iterations;

        /// <summary>
        /// Remaining error against the goal, in the same units as the solver's tolerance.
        /// By default, the solve counts as converged when this is at most the solver's Tolerance.
        /// </summary>
        public readonly float Error;

        public SolveResult(int iterations, float error)
        {
            Iterations = iterations;
            Error = error;
        }
    }

    /// <summary>
    /// Base class for every OpenIK solver component. It owns the per-frame update, the solve and apply
    /// steps, <see cref="LastSolution"/>, and the application of solutions with joint speed limits.
    /// </summary>
    /// <remarks>
    /// Each <see cref="Step"/> first calls <see cref="Solve"/>, which computes <see cref="LastSolution"/>
    /// without touching the transforms. When ApplyMode is Automatic, it then calls
    /// <see cref="Apply"/>, which moves the transforms toward that solution within the joints'
    /// speed limits.
    ///
    /// Solvers for one chain toward one target derive from <see cref="SingleChainSolverBase"/>. A
    /// solver that builds its own joints derives from this class directly and implements its abstract
    /// members.
    /// </remarks>
    public abstract class OpenIKSolverBase : MonoBehaviour
    {
        [Header("Execution")]
        [Tooltip("When the solver runs.\n" +
                 "• LateUpdate: every frame, after the Animator.\n" +
                 "• FixedUpdate: every fixed step, in sync with physics. Not for animated joints.\n" +
                 "• Manual: only when a script calls Step, or Solve and Apply.")]
        [SerializeField] private UpdateMode updateMode = UpdateMode.LateUpdate;

        [Tooltip("Smooths the chain between fixed steps, like Rigidbody interpolation. The visible pose trails the solved pose by up to " +
                 "one fixed step. Only works with Apply Mode set to Automatic.")]
        [SerializeField] private bool interpolate = true;

        [Tooltip("What the solver does with each solution.\n" +
                 "• Automatic: applies it to the chain, within the joints' speed limits.\n" +
                 "• Manual: leaves the chain in place. Scripts can read LastSolution or call Apply.")]
        [FormerlySerializedAs("mode")]
        [SerializeField] private ApplyMode applyMode = ApplyMode.Automatic;

        [Tooltip("Maximum solver iterations per frame. Higher values allow more refinement but cost more processing time. Stops early once the solve result is within Tolerance.")]
        [Min(0)]
        [SerializeField] private int maxIterations = 10;

        [Tooltip("Optional. The rig's saved reference pose, from which the solver measures joint limits and segment lengths. " +
                 "If empty, the solver uses the pose the joints are in when it initializes.")]
        [SerializeField] private IKReferencePose referencePose;

        [Tooltip("Start each solve from the reference pose instead of from the current pose, so the result does not depend on the previous frame.")]
        [FormerlySerializedAs("solveFromRestPose")]
        [SerializeField] private bool solveFromReferencePose;

        [Tooltip("Coordinate speed-limited joints so they reach the solved pose together. Faster joints slow down to match " +
                 "the slowest. Each joint stays within its own speed limit.")]
        [SerializeField] private bool synchronizeLimitedJoints;

        [Tooltip("Blends the incoming pose, such as the animation, with the IK pose. At zero, IK has no effect. At one, the joints take the full IK pose.")]
        [Range(0f, 1f)]
        [SerializeField] private float weight = 1f;

        [Tooltip("For animated rigs. Puts the joints back in their initialization pose each frame, before the Animator runs. " +
                 "Without it, a joint that a clip does not key can keep its last IK pose.")]
        [SerializeField] private bool resetBeforeAnimation;

        [Tooltip("Read joint constraints and speed limits once, when the solver initializes. Changes made after are ignored.")]
        [SerializeField] private bool staticSolverConfiguration;

        [Tooltip("Choose when to draw the chain's joints and segments.")]
        [FormerlySerializedAs("boneGizmoMode")]
        [SerializeField] private GizmoDrawMode gizmoMode = GizmoDrawMode.SelectedOnly;

        private readonly SolverChain _chain = new();
        private readonly IKSolverOutput _output = new();
        private readonly IKPoseApplier _applier = new();
        private IKApplicationStatus _applicationStatus = IKApplicationStatus.NotApplied;

        // Unity can retain private serializable fields across a script reload, while _chain starts
        // empty. Reset these flags so the next solve initializes the chain again.
        [NonSerialized] private bool _isInitialized;

        // True when the next initialization measures the joints of the last chain in the same pose again.
        [NonSerialized] private bool _keepsJointLimits;

        // True while speed-limited joints lag behind LastSolution, so the next solve starts from it.
        [NonSerialized] private bool _hasLaggingSolution;

        // The chain's local pose at initialization, for Reset Before Animation.
        [NonSerialized] private Vector3[] _initialLocalPositions = Array.Empty<Vector3>();
        [NonSerialized] private Quaternion[] _initialLocalRotations = Array.Empty<Quaternion>();

        // Root-parent rotation that LastSolution was solved with.
        [NonSerialized] private Quaternion _solvedRootParentRotation = Quaternion.identity;
        [NonSerialized] private Quaternion? _endRotationGoal;

        // Each joint's incoming pose. Empty unless TracksIncomingPose is true.
        private readonly IncomingPose _incomingPose = new();

        // Fixed-step interpolation: the chain's local pose before and after the latest fixed step.
        [NonSerialized] private Vector3[] _previousLocalPositions = Array.Empty<Vector3>();
        [NonSerialized] private Quaternion[] _previousLocalRotations = Array.Empty<Quaternion>();
        [NonSerialized] private Vector3[] _solvedLocalPositions = Array.Empty<Vector3>();
        [NonSerialized] private Quaternion[] _solvedLocalRotations = Array.Empty<Quaternion>();
        [NonSerialized] private bool _hasSolvedLocalPose;
        [NonSerialized] private bool _showsInterpolatedPose;
        [NonSerialized] private bool _isFixedStepping;

        /// <summary>
        /// Fires after every solve, before the solution is applied. Subscribers receive the solver's
        /// reused IKSolverOutput; copy any data you need to keep.
        /// </summary>
        public event Action<IKSolverOutput> Solved;

        /// <summary>
        /// Fires after a solution is written to the transforms, by <see cref="Apply"/> or
        /// <see cref="SnapToSolution"/>, with the resulting <see cref="ApplicationStatus"/>.
        /// </summary>
        public event Action<IKApplicationStatus> Applied;

        /// <summary>When the solver runs.</summary>
        public UpdateMode UpdateMode
        {
            get => updateMode;
            set => updateMode = value;
        }

        /// <summary>
        /// When true, a solver in FixedUpdate mode with Automatic apply smooths the chain between fixed
        /// steps, like Rigidbody interpolation.
        /// </summary>
        /// <remarks>
        /// The transforms show a pose blended between the last two fixed steps, so they trail the
        /// solved pose by up to one fixed step. Before each fixed step the solver restores the solved
        /// pose, so physics and the next solve never see the blended one.
        /// </remarks>
        public bool Interpolate
        {
            get => interpolate;
            set => interpolate = value;
        }

        /// <summary>Whether <see cref="Step"/> writes each solution to the transforms.</summary>
        public ApplyMode ApplyMode
        {
            get => applyMode;
            set => applyMode = value;
        }

        /// <summary>Blends the incoming pose (0) with the full IK pose (1). Animate it to fade IK in or out.</summary>
        /// <remarks>LastSolution always holds the full IK pose. A blended pose can lie outside the joint limits.</remarks>
        public float Weight
        {
            get => weight > 0f ? Mathf.Min(weight, 1f) : 0f;
            set => weight = value > 0f ? Mathf.Min(value, 1f) : 0f;
        }

        /// <summary>Maximum number of iterations per solve.</summary>
        public int MaxIterations
        {
            get => maxIterations;
            set => maxIterations = Mathf.Max(0, value);
        }

        /// <summary>When true, each solve starts from the reference pose instead of the current pose.</summary>
        public bool SolveFromReferencePose
        {
            get => solveFromReferencePose;
            set => solveFromReferencePose = value;
        }

        /// <summary>Legacy name for <see cref="SolveFromReferencePose"/>, kept for compatibility.</summary>
        [Obsolete("Use SolveFromReferencePose instead.")]
        public bool SolveFromRestPose
        {
            get => SolveFromReferencePose;
            set => SolveFromReferencePose = value;
        }

        /// <summary>
        /// The rig's saved reference pose, or null to use the pose the joints are in at initialization.
        /// Assigning a different pose makes the next solve initialize again.
        /// </summary>
        public IKReferencePose ReferencePose
        {
            get => referencePose;
            set { if (referencePose != value) { referencePose = value; ResetInitialization(); } }
        }

        /// <summary>
        /// When true, <see cref="Apply"/> slows speed-limited joints that cannot reach the solved pose
        /// in one step by a common factor, so they arrive together.
        /// </summary>
        public bool SynchronizeLimitedJoints
        {
            get => synchronizeLimitedJoints;
            set => synchronizeLimitedJoints = value;
        }

        /// <summary>
        /// When true, the joints go back to their initialization pose each frame, before the Animator runs.
        /// </summary>
        /// <remarks>
        /// Use it when a clip does not key every joint. Such a joint otherwise keeps its last IK pose, and the
        /// next solve builds on it. Leave it off for joints with speed limits, because they then start from
        /// the initialization pose in every frame.
        /// </remarks>
        public bool ResetBeforeAnimation
        {
            get => resetBeforeAnimation;
            set => resetBeforeAnimation = value;
        }

        /// <summary>
        /// When true, joint constraints and speed limits are read once at initialization and later
        /// changes to them are ignored.
        /// </summary>
        public bool StaticSolverConfiguration
        {
            get => staticSolverConfiguration;
            set => staticSolverConfiguration = value;
        }

        /// <summary>When the Scene view draws the chain's joints and segments.</summary>
        public GizmoDrawMode GizmoMode => gizmoMode;

        /// <summary>Legacy name for <see cref="GizmoMode"/>, kept for compatibility.</summary>
        [Obsolete("Use GizmoMode instead.")]
        public GizmoDrawMode BoneGizmoMode => GizmoMode;

        /// <summary>
        /// The runtime chain: per-joint solver state and the constraints bound to each joint.
        /// Empty until the solver initializes.
        /// </summary>
        public SolverChain Chain => _chain;

        /// <summary>
        /// Result of the most recent solve: the solved pose and its convergence statistics. While
        /// joint speed limits are active, the transforms can still be moving toward this pose; see
        /// <see cref="ApplicationStatus"/>.
        /// </summary>
        /// <remarks>The result buffers are reused on the next solve. Copy pose data you need to keep.</remarks>
        public IKSolverOutput LastSolution => _output;

        /// <summary>Legacy name for <see cref="LastSolution"/>, kept for compatibility. Use LastSolution in new code.</summary>
        public IKSolverOutput LastOutput => LastSolution;

        /// <summary>
        /// What happened when <see cref="LastSolution"/> was applied to the transforms. Its Applied
        /// flag is false until the latest solution is applied.
        /// </summary>
        public IKApplicationStatus ApplicationStatus => _applicationStatus;

        /// <summary>Name used in log messages, for example "FABRIK Solver".</summary>
        protected virtual string SolverName => GetType().Name;

        /// <summary>True when the solver controls the end joint's rotation, so applying writes it.</summary>
        protected virtual bool WritesEndRotation => false;

        /// <summary>False when the solver keeps slider segments rigid. The solver then warns about enabled sliders.</summary>
        protected virtual bool SupportsSliderTranslation => true;

        /// <summary>
        /// Checks the setup before the chain is built, when the solver initializes.
        /// </summary>
        /// <returns>
        /// False when the setup is invalid. Log the reason and disable the component before returning,
        /// as the built-in solvers do.
        /// </returns>
        protected abstract bool ValidateSetup();

        /// <summary>
        /// Builds the runtime chain after <see cref="ValidateSetup"/> passed. To build a tree of joints,
        /// use <see cref="SolverChain.Initialize(IReadOnlyList{Transform}, IReadOnlyList{int})"/>.
        /// </summary>
        /// <param name="chain">The solver's chain, to initialize.</param>
        protected abstract void BuildChain(SolverChain chain);

        /// <summary>True when the solver has a goal to solve toward. Solve does nothing while it is false.</summary>
        protected abstract bool HasGoal { get; }

        /// <summary>
        /// Moves the chain's solver state toward the solver's goals.
        /// </summary>
        /// <remarks>
        /// When this is called, Chain holds the pose to start from and up-to-date
        /// constraints. Read and write only the <see cref="SolverJoint"/> solver state; the base class
        /// copies the result into <see cref="LastSolution"/> and applies it.
        /// </remarks>
        /// <returns>The iteration count and the remaining error.</returns>
        protected abstract SolveResult SolveChain();

        /// <summary>Whether a solve result counts as converged.</summary>
        /// <param name="result">The result SolveChain returned.</param>
        protected abstract bool IsConverged(in SolveResult result);

        /// <summary>
        /// Distance in meters from the applied end effector to its target, read from the transforms after
        /// application, for <see cref="ApplicationStatus"/>. With several targets, return the largest.
        /// Only called while HasGoal is true.
        /// </summary>
        protected abstract float ComputeActualPositionError();

        /// <summary>Called once after the chain is built, before the first solve.</summary>
        protected virtual void OnInitialized() { }

        /// <summary>Called after one or more joints were bound to different constraint types.</summary>
        protected virtual void OnConstraintsRebound() { }

        // Called after each configuration refresh, before the starting pose is set. Rebound is true when
        // a joint was bound to a different constraint type. SingleChainSolverBase uses it for its poles,
        // so it works even when a solver overrides OnConstraintsRebound without calling the base method.
        private protected virtual void OnConfigurationRefreshed(bool rebound) { }

        // False while a script can still assign the rest of the setup. Awake then leaves the setup to the
        // first solve.
        private protected virtual bool IsConfigured => true;

        // True when the solver remembers the incoming pose. Weight then blends from that pose, also when
        // nothing animates the joints.
        private protected virtual bool TracksIncomingPose => false;

        // True when each solve starts from the incoming pose instead of the last result. Needs TracksIncomingPose.
        private protected virtual bool StartsFromIncomingPose => false;

        /// <summary>
        /// Angle in degrees between the actual end orientation and the target's orientation objective,
        /// read from the transforms after application. NaN for solvers without an orientation objective.
        /// </summary>
        protected virtual float ComputeActualOrientationError() => float.NaN;

        /// <summary>
        /// Validates the setup and builds the chain again, for solvers whose joints change at runtime.
        /// With a ReferencePose, the rebuilt chain reads it again. Without one, the chain captures the
        /// transforms as they are, so first put the joints back in the pose you want as the reference.
        /// </summary>
        /// <returns>False when the new setup is invalid. The solver then stays uninitialized.</returns>
        protected bool Rebuild()
        {
            return Initialize();
        }

        // True after the chain was built from a valid setup.
        internal bool IsInitialized => _isInitialized;

        // Makes the next solve validate the setup and measure the chain in its pose at that moment.
        private protected void ResetInitialization()
        {
            _isInitialized = false;
            _keepsJointLimits = false;
        }

        // Makes the next solve validate the setup and measure the chain again, for example with other joints
        // or after a scale change. Joints that stay in the chain keep their joint limits.
        internal void MeasureAgain()
        {
            _keepsJointLimits = _keepsJointLimits || _isInitialized;
            _isInitialized = false;
        }

        private void Awake()
        {
            if (IsConfigured)
            {
                Initialize();
            }
        }

        // Runs before the Animator evaluates, which then overwrites the joints it animates.
        private void Update()
        {
            if (resetBeforeAnimation)
                ResetToInitialPose();
        }

        // Puts the joints back in their pose at initialization, for Reset Before Animation. Runs at every
        // weight: Update comes before the Animator writes an animated Weight, and at zero weight the joints
        // must not keep an earlier IK result.
        internal void ResetToInitialPose()
        {
            bool canReset = _isInitialized && CanWriteLocalPose(_initialLocalPositions);
            if (canReset)
            {
                WriteLocalPose(_initialLocalPositions, _initialLocalRotations);
            }
        }

#if UNITY_EDITOR
        // Builds a fresh preview chain from the current pose. Suppresses setup logs and preserves
        // the component's enabled state.
        internal bool BeginPreview()
        {
            bool wasEnabled = enabled;
            bool wasLogging = Debug.unityLogger.logEnabled;
            Debug.unityLogger.logEnabled = false;
            try
            {
                return Initialize();
            }
            finally
            {
                Debug.unityLogger.logEnabled = wasLogging;
                enabled = wasEnabled;
            }
        }

        // Drops the preview chain, so the Pose Tool and Play mode start from their own pose.
        internal void EndPreview()
        {
            ResetInitialization();
            _incomingPose.Clear();
        }

        // Inspector edits must refresh preview constraints even with Static Solver Configuration on.
        internal bool SolvePreview()
        {
            if (!_isInitialized || _chain.ReferencePose != referencePose)
            {
                bool initialized = BeginPreview();
                if (!initialized)
                {
                    return false;
                }
            }
            return Solve(true);
        }
#endif

        private void FixedUpdate()
        {
            if (updateMode != UpdateMode.FixedUpdate)
                return;

            if (Weight <= 0f)
            {
                SkipAtZeroWeight(true);
                return;
            }

            if (InterpolatesFixedSteps)
            {
                // Start the step from the solved pose, which also becomes the start of the next blend.
                RestoreSolvedLocalPose();
                if (_hasSolvedLocalPose)
                    CopyLocalPose(_solvedLocalPositions, _solvedLocalRotations, _previousLocalPositions, _previousLocalRotations);
            }
            else
            {
                StopInterpolation();
            }

            _isFixedStepping = true;
            try
            {
                Step(Time.fixedDeltaTime);
            }
            finally
            {
                _isFixedStepping = false;
            }
        }

        private void LateUpdate()
        {
            if (Weight <= 0f)
            {
                SkipAtZeroWeight(updateMode != UpdateMode.Manual);
                return;
            }

            if (InterpolatesFixedSteps)
            {
                // Rigidbody interpolation uses the same blend factor.
                ShowInterpolatedPose((float)((Time.timeAsDouble - Time.fixedTimeAsDouble) / Time.fixedDeltaTime));
                return;
            }

            StopInterpolation();
            if (updateMode == UpdateMode.LateUpdate)
                Step(Time.deltaTime);
        }

        /// <summary>
        /// Runs one solver update: solves, then applies the solution when ApplyMode is Automatic.
        /// With UpdateMode set to LateUpdate, the solver calls this every frame with scaled delta time.
        /// With FixedUpdate, it runs every fixed step with the fixed time step. At zero weight, it skips both
        /// solving and application. To read the solution at zero weight, call Solve yourself.
        /// </summary>
        /// <param name="deltaTime">Elapsed time for the joint speed limits.</param>
        public void Step(float deltaTime)
        {
            if (Weight <= 0f)
            {
                SkipAtZeroWeight(true);
                return;
            }

            if (Solve() && applyMode == ApplyMode.Automatic)
                Apply(deltaTime);
        }

        // Takes the joints back to the incoming pose, unless a script decides when this solver moves them.
        private void SkipAtZeroWeight(bool movesJoints)
        {
            ClearInterpolation();
            if (movesJoints && applyMode == ApplyMode.Automatic)
            {
                _incomingPose.Restore();
            }
            _hasLaggingSolution = false;
            _applicationStatus = IKApplicationStatus.NotApplied;
        }

        /// <summary>
        /// Solves the chain toward its target, or targets, and stores the result in
        /// <see cref="LastSolution"/>. Never writes transforms.
        /// </summary>
        /// <returns>False when the solver is not set up or has no target, so nothing was solved.</returns>
        public bool Solve()
        {
            return Solve(false);
        }

        // Leg Grounder swings the leg and sets the foot rotation in the solver state only. Apply still writes
        // the transforms, so joint limits, speed limits, and Weight keep working on the legs.
        internal bool SolveWithEndRotation(Quaternion rootSwing, Quaternion endRotation)
        {
            // Grounding follows the fresh animation even while speed-limited joints lag.
            _hasLaggingSolution = false;
            return Solve(false, rootSwing, endRotation);
        }

        private bool Solve(bool refreshConfiguration, Quaternion? rootSwing = null, Quaternion? endRotation = null)
        {
            // Catches a ReferencePose assigned in the Inspector, which bypasses the property setter.
            if (_chain.ReferencePose != referencePose) ResetInitialization();
            if ((!_isInitialized && !Initialize()) || !HasGoal)
                return false;

            if (refreshConfiguration || !staticSolverConfiguration)
                OnConfigurationRefreshed(RefreshConfiguration());

            SetStartingPose();
            if (rootSwing.HasValue)
            {
                _chain.Joints[0].SolverRotation = rootSwing.Value * _chain.Joints[0].SolverRotation;
                _chain.RotateAndRepositionDownstream(0, rootSwing.Value);
            }
            _solvedRootParentRotation = _chain.RootParentRotation;

            SolveResult result = SolveChain();
            _endRotationGoal = endRotation;
            if (endRotation.HasValue)
            {
                int endIndex = _chain.Count - 1;
                SolverJoint end = _chain.Joints[endIndex];
                end.SolverRotation = end.ClampRotation(_chain.GetParentSolverRotation(endIndex), endRotation.Value, endRotation.Value);
            }
            _output.Populate(_chain, result.Iterations, result.Error, IsConverged(result), endRotation.HasValue || WritesEndRotation);

            // The new solution has not been applied yet.
            _applicationStatus = IKApplicationStatus.NotApplied;
            Solved?.Invoke(_output);
            return true;
        }

        /// <summary>
        /// Moves the transforms toward <see cref="LastSolution"/>, then blends by Weight. A joint with a
        /// speed limit moves by at most its speed times <paramref name="deltaTime"/>. Zero weight applies
        /// no IK.
        /// </summary>
        /// <remarks>
        /// When ApplyMode is Automatic, <see cref="Step"/> already applies each
        /// solution; calling this method as well applies it twice.
        /// </remarks>
        /// <param name="deltaTime">Elapsed time for the speed limits. Zero or less keeps limited joints still.</param>
        /// <returns>
        /// The resulting status, which also becomes <see cref="ApplicationStatus"/>. Not applied when
        /// the chain is uninitialized or no output matches it, for example before the first solve.
        /// </returns>
        public IKApplicationStatus Apply(float deltaTime)
        {
            if (!_isInitialized || !_output.MatchesChain(_chain))
                return IKApplicationStatus.NotApplied;

            if (TracksIncomingPose && Weight < 1f)
            {
                // Speed-limited joints continue from where they are, until IK has no more influence.
                bool continues = Weight > 0f && IKPoseApplier.HasActiveSpeedLimits(_chain);
                if (!continues)
                {
                    _incomingPose.Restore();
                }
            }
            OnPoseApplied(_applier.Apply(_output, _chain, deltaTime, synchronizeLimitedJoints, Weight));
            return _applicationStatus;
        }

        /// <summary>
        /// Applies <see cref="LastSolution"/> at the current Weight, ignoring speed limits.
        /// It does not solve again. Use full weight to initialize a chain or recover after a teleport.
        /// </summary>
        /// <returns>False at zero weight, when the chain is uninitialized, or when no output matches it.</returns>
        public bool SnapToSolution()
        {
            if (!_isInitialized || !_output.MatchesChain(_chain))
                return false;

            if (Weight < 1f)
            {
                _incomingPose.Restore();
            }
            OnPoseApplied(_applier.Apply(_output, _chain, 0f, false, Weight, true));
            return _applicationStatus.Applied;
        }

        // Validates the setup and builds the chain. Disables the component when the setup is invalid.
        private bool Initialize()
        {
            _isInitialized = false;
            // Measure a rebuilt chain in the incoming pose, not in the last result.
            _incomingPose.Restore();
            _incomingPose.Clear();
            if (!ValidateSetup())
                return false;

            // Joint limits are relative to the measured pose. Turn joints that were measured before back to
            // that pose while the new chain is built.
            SolverJoint[] measuredJoints = _keepsJointLimits ? _chain.Joints : Array.Empty<SolverJoint>();
            Vector3[] measuredPositions = _initialLocalPositions;
            Quaternion[] measuredRotations = _initialLocalRotations;
            _keepsJointLimits = false;
            SwapLocalPose(measuredJoints, measuredPositions, measuredRotations);
            _chain.ReferencePose = referencePose;
            try
            {
                BuildChain(_chain);
                _initialLocalPositions = new Vector3[_chain.Count];
                _initialLocalRotations = new Quaternion[_chain.Count];
                ReadLocalPose(_initialLocalPositions, _initialLocalRotations);
            }
            catch (ArgumentException exception) when (referencePose != null)
            {
                Debug.LogError($"[OpenIK] {SolverName} disabled: {exception.Message}", this);
                enabled = false;
                return false;
            }
            finally
            {
                SwapLocalPose(measuredJoints, measuredPositions, measuredRotations);
            }

            if (TracksIncomingPose)
            {
                foreach (SolverJoint joint in _chain.Joints)
                {
                    _incomingPose.Add(joint.Transform);
                }
            }

            _hasLaggingSolution = false;
            _hasSolvedLocalPose = false;
            _showsInterpolatedPose = false;
            WarnIfSlidersUnsupported();
            OnInitialized();
            _isInitialized = true;
            return true;
        }

        // Pulls the latest joint component settings into the runtime constraints. Returns true when
        // any joint was bound to a different constraint type.
        private bool RefreshConfiguration()
        {
            _chain.UpdateConstraints();
            bool rebound = _chain.RefreshConstraintBindings();
            _chain.ApplyRuntimeConfigs();
            _chain.ComputeChainLength();

            if (rebound)
            {
                WarnIfSlidersUnsupported();
                OnConstraintsRebound();
            }

            return rebound;
        }

        // Sets the solver state to the pose this solve starts from:
        // - the reference pose, when Solve From Reference Pose is on;
        // - the incoming pose, for a solver that must not build on its last result;
        // - LastSolution, while speed-limited joints are still moving toward it, because solving
        //   from the lagging transforms can flip between two IK solutions every frame;
        // - otherwise, the current pose of the actual transforms.
        private void SetStartingPose()
        {
            _incomingPose.Read();
            if (solveFromReferencePose)
                _chain.SyncSolverStateFromReferencePose();
            else if (StartsFromIncomingPose)
                _chain.SyncSolverStateFromIncomingPose(_incomingPose);
            else if (_hasLaggingSolution && _output.MatchesChain(_chain))
                _chain.SyncSolverStateFromOutput(_output, _solvedRootParentRotation);
            else
                _chain.SyncSolverStateFromTransforms();

            // Only the next apply decides whether the joints still lag.
            _hasLaggingSolution = false;
        }

        // Runs after every write to the transforms: completes the status with the actual target
        // errors, decides where the next solve starts, and fires the Applied event.
        private void OnPoseApplied(IKApplicationStatus status)
        {
            _applicationStatus = WithActualTargetErrors(status);
            KeepSolutionForNextSolve();
            if (status.Applied)
            {
                _incomingPose.RecordResult();
                RecordSolvedLocalPose();
                Applied?.Invoke(_applicationStatus);
            }
            else
            {
                ClearInterpolation();
            }
        }

        private bool InterpolatesFixedSteps =>
            interpolate && updateMode == UpdateMode.FixedUpdate && applyMode == ApplyMode.Automatic;

        // Records the pose just written to the transforms as the end point of the interpolation.
        // A pose written outside a fixed step, for example by SnapToSolution, shows without blending.
        private void RecordSolvedLocalPose()
        {
            _showsInterpolatedPose = false;
            if (!InterpolatesFixedSteps)
            {
                _hasSolvedLocalPose = false;
                return;
            }

            int count = _chain.Count;
            if (_solvedLocalPositions.Length != count)
            {
                _previousLocalPositions = new Vector3[count];
                _previousLocalRotations = new Quaternion[count];
                _solvedLocalPositions = new Vector3[count];
                _solvedLocalRotations = new Quaternion[count];
                _hasSolvedLocalPose = false;
            }

            ReadLocalPose(_solvedLocalPositions, _solvedLocalRotations);
            if (!_hasSolvedLocalPose || !_isFixedStepping)
                CopyLocalPose(_solvedLocalPositions, _solvedLocalRotations, _previousLocalPositions, _previousLocalRotations);
            _hasSolvedLocalPose = true;
        }

        // Writes a blend between the previous and the latest fixed-step pose. Zero shows the previous pose.
        private void ShowInterpolatedPose(float blend)
        {
            if (!_hasSolvedLocalPose || !CanWriteLocalPose(_solvedLocalPositions))
                return;

            // The Animator may have written a new pose, which the blend is about to overwrite.
            _incomingPose.Read();
            blend = Mathf.Clamp01(blend);
            SolverJoint[] joints = _chain.Joints;
            for (int i = 0; i < joints.Length; i++)
            {
                joints[i].Transform.SetLocalPositionAndRotation(
                    Vector3.Lerp(_previousLocalPositions[i], _solvedLocalPositions[i], blend),
                    Quaternion.Slerp(_previousLocalRotations[i], _solvedLocalRotations[i], blend));
            }

            _incomingPose.RecordResult();
            _showsInterpolatedPose = true;
        }

        // Puts the transforms back in the latest solved pose after ShowInterpolatedPose.
        private void RestoreSolvedLocalPose()
        {
            if (!_showsInterpolatedPose)
                return;

            _showsInterpolatedPose = false;
            if (_hasSolvedLocalPose && CanWriteLocalPose(_solvedLocalPositions))
            {
                WriteLocalPose(_solvedLocalPositions, _solvedLocalRotations);
                _incomingPose.RecordResult();
            }
        }

        // Leaves the solved pose on the transforms and forgets it, for example after a mode change.
        private void StopInterpolation()
        {
            RestoreSolvedLocalPose();
            _hasSolvedLocalPose = false;
        }

        // At zero weight, discard cached poses without writing them back to the rig.
        private void ClearInterpolation()
        {
            _showsInterpolatedPose = false;
            _hasSolvedLocalPose = false;
        }

        // A stored pose fits the chain when it has one entry per joint and every joint still exists.
        private bool CanWriteLocalPose(Vector3[] positions)
        {
            if (positions.Length != _chain.Count)
                return false;

            foreach (SolverJoint joint in _chain.Joints)
            {
                if (joint.Transform == null)
                    return false;
            }

            return true;
        }

        private void ReadLocalPose(Vector3[] positions, Quaternion[] rotations)
        {
            SolverJoint[] joints = _chain.Joints;
            for (int i = 0; i < joints.Length; i++)
                joints[i].Transform.GetLocalPositionAndRotation(out positions[i], out rotations[i]);
        }

        private void WriteLocalPose(Vector3[] positions, Quaternion[] rotations)
        {
            SolverJoint[] joints = _chain.Joints;
            for (int i = 0; i < joints.Length; i++)
                joints[i].Transform.SetLocalPositionAndRotation(positions[i], rotations[i]);
        }

        // Exchanges the joints' local pose with the given one. A second call puts the joints back. Only IK moves
        // sliders along their segment, so the other joints keep their position.
        private static void SwapLocalPose(SolverJoint[] joints, Vector3[] positions, Quaternion[] rotations)
        {
            for (int i = 0; i < joints.Length; i++)
            {
                Transform joint = joints[i].Transform;
                if (joint == null)
                {
                    continue;
                }
                joint.GetLocalPositionAndRotation(out Vector3 currentPosition, out Quaternion currentRotation);
                joint.localRotation = rotations[i];
                rotations[i] = currentRotation;
                if (joints[i].Segment.RequiresExplicitTransformPosition)
                {
                    joint.localPosition = positions[i];
                    positions[i] = currentPosition;
                }
            }
        }

        private static void CopyLocalPose(Vector3[] fromPositions, Quaternion[] fromRotations, Vector3[] toPositions, Quaternion[] toRotations)
        {
            Array.Copy(fromPositions, toPositions, fromPositions.Length);
            Array.Copy(fromRotations, toRotations, fromRotations.Length);
        }

        // Keeps LastSolution as the next solve's starting pose while speed-limited joints lag behind it.
        private void KeepSolutionForNextSolve()
        {
            _hasLaggingSolution = _applicationStatus.Applied
                && (_applicationStatus.AnyJointLimited || _applicationStatus.AnyJointBlocked);
        }

        private IKApplicationStatus WithActualTargetErrors(IKApplicationStatus status)
        {
            if (!status.Applied || !HasGoal || _chain.Count == 0)
                return status;

            float positionError = ComputeActualPositionError();
            float orientationError = ComputeActualOrientationError();
            if (_endRotationGoal.HasValue)
            {
                Transform end = _chain.Joints[_chain.Count - 1].Transform;
                orientationError = Quaternion.Angle(end.rotation, _endRotationGoal.Value);
            }
            return status.WithTargetErrors(positionError, orientationError);
        }

        private void WarnIfSlidersUnsupported()
        {
            if (SupportsSliderTranslation)
                return;

            foreach (SolverJoint joint in _chain.Joints)
            {
                if (joint.Segment != null && joint.Segment.RequiresExplicitTransformPosition)
                {
                    Debug.LogWarning($"[OpenIK] The {SolverName} does not solve slider translation. Slider segments stay at their current length.", this);
                    return;
                }
            }
        }
    }
}
