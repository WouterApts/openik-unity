using System;
using System.Collections.Generic;
using UnityEngine;

namespace OpenIK
{
    /// <summary>Selects when Leg Grounder runs.</summary>
    public enum GrounderUpdateMode
    {
        /// <summary>Step the grounder every frame in LateUpdate with scaled delta time.</summary>
        LateUpdate,

        /// <summary>Never step automatically. Call <see cref="LegGrounder.Step"/> from your own code.</summary>
        Manual
    }

    /// <summary>Selects how Leg Grounder decides whether a foot is planted.</summary>
    public enum ContactSource
    {
        /// <summary>Uses the height of the animated sole above the Root plane.</summary>
        SoleHeight,

        /// <summary>
        /// Reads each leg's contact curve from an Animator float parameter: 1 while planted, 0 while
        /// swinging. A clip without a curve gives -1, and the leg then uses its sole height.
        /// </summary>
        ContactCurves
    }

    /// <summary>Moves the feet and hips of an animated character to fit the ground.</summary>
    /// <remarks>
    /// Calibrate the feet while the character stands flat on the Root plane. The grounder runs the leg
    /// solvers itself. While it is disabled, the legs follow the animation.
    /// </remarks>
    [AddComponentMenu("OpenIK/Leg Grounder", 20)]
    public partial class LegGrounder : MonoBehaviour
    {
        [Tooltip("Defines the Root plane: the floor the animation was made on. Foot heights and the ground search are measured from it.")]
        [SerializeField] private Transform root;

        [Tooltip("The hips bone, lowered or raised so the legs reach the ground. Leave empty to adjust only the legs.")]
        [SerializeField] private Transform hips;

        [Tooltip("One entry per leg. Each needs a single-chain solver with a Target.")]
        [SerializeField] private List<Leg> legs = new();

        [Tooltip("Blends the incoming pose, such as the animation, with the corrected pose. At zero, Leg Grounder has no effect.")]
        [Range(0f, 1f)]
        [SerializeField] private float weight = 1f;

        [Tooltip("When the Leg Grounder runs.\n" +
                 "• LateUpdate: every frame, after the Animator.\n" +
                 "• Manual: only when a script calls Step.")]
        [SerializeField] private GrounderUpdateMode updateMode = GrounderUpdateMode.LateUpdate;

        [Tooltip("Layers that count as ground. Leave out the character's own colliders.")]
        [SerializeField] private LayerMask groundLayers = Physics.DefaultRaycastLayers;

        [Tooltip("How far above and below the Root plane to look for ground, in meters.")]
        [Min(0.01f)]
        [SerializeField] private float maxStepHeight = 0.5f;

        [Tooltip("The steepest slope feet tilt to match, in degrees.")]
        [Range(0f, 89f)]
        [SerializeField] private float maxFootAngle = 40f;

        [Tooltip("How far the toes can bend up, in degrees, including their bend in the animation.")]
        [Range(0f, 90f)]
        [SerializeField] private float maxToeLift = 45f;

        [Tooltip("How far behind its hip, in leg lengths, a planted foot starts to trail and may lift its heel.")]
        [Range(0f, 1f)]
        [SerializeField] private float trailingStart = 0.1f;

        [Tooltip("How far behind its hip, in leg lengths, a planted foot trails fully.")]
        [Range(0f, 1f)]
        [SerializeField] private float fullyTrailing = 0.3f;

        [Tooltip("How the Leg Grounder decides whether each foot is planted.\n" +
                 "• Sole Height: from the sole's height in the animation.\n" +
                 "• Contact Curves: from a curve for each foot in the clips. A clip without curves uses Sole Height.")]
        [SerializeField] private ContactSource contactSource = ContactSource.SoleHeight;

        [Tooltip("The Animator that plays the clips with contact curves. If empty, the Animator on Root is used.")]
        [SerializeField] private Animator animator;

        [Tooltip("With Sole Height contact, a sole this close to the Root plane, in leg lengths, counts as planted and is pulled onto the ground.")]
        [Range(0f, 0.5f)]
        [SerializeField] private float plantedClearance = 0.0225f;

        [Tooltip("A sole this high above the Root plane, in leg lengths, counts as swinging.")]
        [Range(0.001f, 0.5f)]
        [SerializeField] private float swingClearance = 0.135f;

        [Tooltip("Foot speed at which Look Ahead Time has its full effect, in leg lengths per second. This helps a fast foot clear steps while its sole is still low. At zero, foot speed has no effect.")]
        [Min(0f)]
        [SerializeField] private float swingSpeed = 1.35f;

        [Tooltip("How far ahead, in seconds, a swinging foot checks the ground, so it rises before a step.")]
        [Min(0f)]
        [SerializeField] private float lookAheadTime = 0.1f;

        [Tooltip("Seconds for a foot to settle at a new height and tilt. Higher is smoother, but feet can briefly float or sink.")]
        [Min(0f)]
        [SerializeField] private float footSmoothTime = 0.1f;

        [Tooltip("How much to correct sliding while a foot is planted. At zero, the foot follows the animation. At one, it stays in place.")]
        [Range(0f, 1f)]
        [SerializeField] private float footLockStrength;

        [Tooltip("Seconds to ease out the foot lock when the foot starts to swing. At zero, the foot lets go immediately.")]
        [Min(0f)]
        [SerializeField] private float footLockReleaseTime = 0.08f;

        [Tooltip("The fastest a foot rises or drops to follow the ground, in meters per second.")]
        [Min(0.01f)]
        [SerializeField] private float maxSupportSpeed = 3f;

        [Tooltip("Seconds for the hips to settle at a new height.")]
        [Min(0f)]
        [SerializeField] private float hipsSmoothTime = 0.12f;

        [Tooltip("Seconds to smooth the up and down motion of the hips in the animation. At zero, the motion does not change. Planted feet limit how high the hips can rise.")]
        [Min(0f)]
        [SerializeField] private float hipsMotionSmoothTime;

        [Tooltip("The furthest the hips are lowered, in meters.")]
        [Min(0f)]
        [SerializeField] private float maxHipsDrop = 0.5f;

        [Tooltip("The furthest a planted leg stretches, as a fraction of its length.")]
        [Range(0.9f, 1f)]
        [SerializeField] private float maxLegExtension = 0.999f;

        [Tooltip("How far ahead, in leg lengths, the hips measure the slope along the direction of travel.")]
        [Range(0f, 0.5f)]
        [SerializeField] private float slopeLookAhead = 0.15f;

        [Tooltip("How much the hips follow the leading foot on a climb. Higher values also release the trailing foot earlier. At zero, the hips move as on level ground.")]
        [Range(0f, 1f)]
        [SerializeField] private float uphillLead = 1f;

        // A contact curve value below this, such as -1, means the clip has no contact curve.
        private const float NoContactCurve = -0.5f;

        // Hips correction along Root's up axis before Weight, with smoothing velocity and target.
        private float _hipsOffset, _hipsVelocity, _hipsTarget;

        // Extra hips drop needed for planted legs after heel lift, smoothed separately.
        private float _reachDrop, _reachDropVelocity;

        // The incoming pose of the hips, leg joints, and toes. The next Step starts from it again when nothing
        // has animated them since.
        private readonly IncomingPose _incomingPose = new();

        // Unity can keep a private field through a script reload, but not the incoming pose above.
        [NonSerialized] private bool _initialized;

        // The Root and Hips that the last initialization used.
        private Transform _initializedRoot, _initializedHips;

        private Vector3 _previousRoot;
        private Vector3 _travelDirection;
        private Vector3 _previousUp;

        // The Animator and controller used to resolve contact parameter names.
        private Animator _contactAnimator;
        private RuntimeAnimatorController _contactController;

        /// <summary>Blends the incoming pose (0) with the corrected pose (1).</summary>
        /// <remarks>The Weight of each leg solver applies as well.</remarks>
        public float Weight
        {
            // An animated weight can overshoot.
            get => Mathf.Clamp01(weight);
            set => weight = Mathf.Clamp01(value);
        }

        /// <summary>When the grounder runs.</summary>
        public GrounderUpdateMode UpdateMode
        {
            get => updateMode;
            set => updateMode = value;
        }

        /// <summary>The transform whose position and up axis define the animation's ground plane.</summary>
        /// <remarks>Null uses this component's transform. Changing Root makes the grounder initialize again.</remarks>
        public Transform Root
        {
            get => root;
            set => root = value;
        }

        /// <summary>The hips bone to raise or lower. Null leaves the hips unchanged.</summary>
        /// <remarks>Changing Hips makes the grounder initialize again.</remarks>
        public Transform Hips
        {
            get => hips;
            set => hips = value;
        }

        /// <summary>The legs, with the results of the last Step.</summary>
        /// <remarks>
        /// Call <see cref="Initialize"/> after changing the scale of the rig.
        /// Recalibrate after changing a leg's joints, toe assignment, or setup pose.
        /// </remarks>
        public IReadOnlyList<Leg> Legs => legs;

        /// <summary>Layers that count as ground. Triggers are ignored.</summary>
        public LayerMask GroundLayers
        {
            get => groundLayers;
            set => groundLayers = value;
        }

        /// <summary>How far above and below the Root plane to look for ground, in meters.</summary>
        public float MaxStepHeight
        {
            get => maxStepHeight;
            set => maxStepHeight = Mathf.Max(0.01f, value);
        }

        /// <summary>The steepest slope feet tilt to match, in degrees, from 0 to 89.</summary>
        public float MaxFootAngle
        {
            get => maxFootAngle;
            set => maxFootAngle = Mathf.Clamp(value, 0f, 89f);
        }

        /// <summary>How the grounder decides whether a foot is planted.</summary>
        public ContactSource ContactSource
        {
            get => contactSource;
            set => contactSource = value;
        }

        /// <summary>The Animator that plays the clips with contact curves. When null, the Animator on Root is used.</summary>
        public Animator Animator
        {
            get => animator;
            set
            {
                animator = value;
                _contactAnimator = null;
            }
        }

        /// <summary>How far ahead, in seconds, a swinging foot checks the ground, so it rises before a step.</summary>
        public float LookAheadTime
        {
            get => lookAheadTime;
            set => lookAheadTime = Mathf.Max(0f, value);
        }

        /// <summary>Seconds for a foot to settle at a new height and tilt.</summary>
        public float FootSmoothTime
        {
            get => footSmoothTime;
            set => footSmoothTime = Mathf.Max(0f, value);
        }

        /// <summary>How much to correct sliding while a foot is planted, from 0 to 1. At 1, the foot stays in place.</summary>
        public float FootLockStrength
        {
            get => footLockStrength;
            set => footLockStrength = Mathf.Clamp01(value);
        }

        /// <summary>Seconds to ease out the foot lock when the foot starts to swing. At 0, the foot lets go immediately.</summary>
        public float FootLockReleaseTime
        {
            get => footLockReleaseTime;
            set => footLockReleaseTime = Mathf.Max(0f, value);
        }

        /// <summary>The fastest a foot rises or drops to follow the ground, in meters per second.</summary>
        /// <remarks>Moving along a slope is not limited.</remarks>
        public float MaxSupportSpeed
        {
            get => maxSupportSpeed;
            set => maxSupportSpeed = Mathf.Max(0.01f, value);
        }

        /// <summary>Seconds for the hips to settle at a new height.</summary>
        public float HipsSmoothTime
        {
            get => hipsSmoothTime;
            set => hipsSmoothTime = Mathf.Max(0f, value);
        }

        /// <summary>Seconds to smooth the up and down motion of the hips in the animation. At 0, the motion does not change.</summary>
        public float HipsMotionSmoothTime
        {
            get => hipsMotionSmoothTime;
            set => hipsMotionSmoothTime = Mathf.Max(0f, value);
        }

        /// <summary>How far behind its hip, in leg lengths, a planted foot starts to trail.</summary>
        public float TrailingStart
        {
            get => trailingStart;
            set
            {
                trailingStart = Mathf.Clamp01(value);
                fullyTrailing = Mathf.Max(fullyTrailing, trailingStart + 0.001f);
            }
        }

        /// <summary>How far behind its hip, in leg lengths, a planted foot trails fully.</summary>
        /// <remarks>Stays above TrailingStart.</remarks>
        public float FullyTrailing
        {
            get => fullyTrailing;
            set => fullyTrailing = Mathf.Max(Mathf.Clamp01(value), trailingStart + 0.001f);
        }

        /// <summary>How far ahead, in leg lengths, the hips measure a slope along the direction of travel.</summary>
        public float SlopeLookAhead
        {
            get => slopeLookAhead;
            set => slopeLookAhead = Mathf.Max(0f, value);
        }

        /// <summary>How much the hips follow the leading foot on a climb, from 0 (as on level ground) to 1.</summary>
        public float UphillLead
        {
            get => uphillLead;
            set => uphillLead = Mathf.Clamp01(value);
        }

        /// <summary>How far Root moved uphill in the last Step, from 0 (level or downhill) to 1.</summary>
        public float Uphill => _uphill;

        /// <summary>
        /// Adds a leg. After the last leg, call <see cref="CalibrateFeet"/> while the character stands flat on
        /// the Root plane.
        /// </summary>
        /// <param name="solver">Solver for the leg, with the joints ordered from the hip to the ankle.</param>
        /// <param name="toes">Optional toe bone under the ankle, hinged across the ball of the foot.</param>
        /// <param name="contactParameter">Optional Animator float parameter with the leg's contact curve.</param>
        /// <returns>The new leg, which reports its state after each Step.</returns>
        public Leg AddLeg(SingleChainSolverBase solver, Transform toes = null, string contactParameter = null)
        {
            var leg = new Leg { solver = solver, toes = toes, contactParameter = contactParameter };
            _contactAnimator = null;
            legs.Add(leg);
            CalibrateLeg(leg, false);
            _initialized = false;
            return leg;
        }

        /// <summary>The last computed hips correction along Root's up axis, after Weight, in meters.</summary>
        /// <remarks>The correction is applied only when Hips is assigned.</remarks>
        public float HipsOffset { get; private set; }

        private void Reset()
        {
            root = transform;
        }

        private void Awake()
        {
            TryInitialize(out _);
        }

        // Keep the measured rig, but clear motion history. A script may have used the leg solvers in the meantime.
        private void OnEnable()
        {
            ResetState();
            TakeOverSolvers();
        }

        // The last pose stays as it is, so a ragdoll can take over from it.
        private void OnDisable()
        {
            ResetState();
        }

        private void OnDestroy()
        {
            ReleaseSolvers();
        }

        private void OnValidate()
        {
            swingClearance = Mathf.Max(swingClearance, plantedClearance + 0.001f);
            fullyTrailing = Mathf.Max(fullyTrailing, trailingStart + 0.001f);
            _contactAnimator = null;
        }

        /// <summary>Measures every foot's ankle height and orientation from the current pose.</summary>
        /// <returns>True when at least one leg exists and every leg has a valid joint chain.</returns>
        /// <remarks>
        /// Stand the character flat on the Root plane first. The sole points toward the toe bone, or along
        /// Root's forward direction without one. The lengths and width of the sole stay as set.
        /// </remarks>
        public bool CalibrateFeet()
        {
            foreach (Leg leg in legs)
            {
                if (!HasValidJoints(leg))
                {
                    return false;
                }
            }
            // Feet that stand on uneven ground now would give the wrong ankle height.
            _incomingPose.Restore();
            foreach (Leg leg in legs)
            {
                CalibrateLeg(leg, true);
            }
            _initialized = false;
            return legs.Count > 0;
        }

        // Record the foot frame, ankle height, and toe setup relative to the ankle, in ankle-local units.
        // Reads transforms only.
        private void CalibrateLeg(Leg leg, bool useToeDirection)
        {
            if (!HasValidJoints(leg))
            {
                return;
            }
            Transform basis = root != null ? root : transform;
            IReadOnlyList<Transform> joints = leg.solver.ChainJoints;
            Transform ankle = joints[joints.Count - 1];
            Vector3 heading = basis.forward;
            if (useToeDirection && leg.toes != null)
            {
                Vector3 toeDirection = Vector3.ProjectOnPlane(leg.toes.position - ankle.position, basis.up);
                if (toeDirection.sqrMagnitude > 1e-8f)
                {
                    heading = toeDirection;
                }
            }
            Quaternion frame = Quaternion.Inverse(ankle.rotation) * Quaternion.LookRotation(heading, basis.up);
            leg.footRotation = frame.eulerAngles;
            float scale = ankle.TransformVector(frame * Vector3.up).magnitude;
            float height = Mathf.Max(0f, Vector3.Dot(ankle.position - basis.position, basis.up));
            leg.ankleHeight = height / Mathf.Max(scale, 1e-6f);
            leg.CalibratedToeHinge = Vector3.zero;
            leg.ToeRest = Quaternion.identity;
            if (leg.toes != null)
            {
                leg.CalibratedToeHinge = ankle.InverseTransformPoint(leg.toes.position);
                leg.ToeRest = Quaternion.Inverse(ankle.rotation) * leg.toes.rotation;
            }
            leg.IsCalibrated = true;
        }

        // True when the leg has a solver with at least two joints and none missing. The solver checks the rest.
        private static bool HasValidJoints(Leg leg)
        {
            if (leg == null || leg.solver == null)
            {
                return false;
            }
            // Step runs this for every leg. A foreach over this interface would allocate memory.
            IReadOnlyList<Transform> joints = leg.solver.ChainJoints;
            for (int i = 0; i < joints.Count; i++)
            {
                if (joints[i] == null)
                {
                    return false;
                }
            }
            return joints.Count >= 2;
        }

        /// <summary>Checks the rig assignments without changing the pose or solver settings.</summary>
        /// <param name="message">The first setup problem, or an empty string when the setup is valid.</param>
        /// <returns>True when the setup is valid.</returns>
        /// <remarks>Initialize also asks each solver to validate and solve its chain.</remarks>
        public bool ValidateSetup(out string message)
        {
            Transform basis = root != null ? root : transform;
            message = "Root must be outside the Hips hierarchy so hips correction does not move the floor plane.";
            if (hips != null && (basis == hips || basis.IsChildOf(hips)))
            {
                return false;
            }
            message = "Add at least one leg solver.";
            if (legs.Count == 0)
            {
                return false;
            }
            var assigned = new HashSet<Transform>();
            for (int i = 0; i < legs.Count; i++)
            {
                Leg leg = legs[i];
                message = $"Leg {i + 1} needs a solver with a valid chain and Target.";
                if (!HasValidJoints(leg) || leg.solver.Target == null)
                {
                    return false;
                }
                foreach (Transform joint in leg.solver.ChainJoints)
                {
                    Transform target = leg.solver.Target;
                    message = $"Leg {i + 1}'s Target must be separate from its joint hierarchy.";
                    if (target == joint || target.IsChildOf(joint) || joint.IsChildOf(target))
                    {
                        return false;
                    }
                    message = "Leg chains must not share joints.";
                    if (!assigned.Add(joint))
                    {
                        return false;
                    }
                }
                message = $"Leg {i + 1}'s hip must be below Hips in the hierarchy.";
                if (hips != null && !leg.solver.ChainJoints[0].IsChildOf(hips))
                {
                    return false;
                }
                message = $"Leg {i + 1}'s toe bone must be below its ankle in the hierarchy.";
                Transform ankle = leg.solver.ChainJoints[leg.solver.ChainJoints.Count - 1];
                if (leg.toes != null && (leg.toes == ankle || !leg.toes.IsChildOf(ankle)))
                {
                    return false;
                }
            }
            message = string.Empty;
            return true;
        }

        /// <summary>Measures the rig again. Call it after you change the scale of the rig.</summary>
        /// <returns>True when the setup is valid.</returns>
        /// <remarks>
        /// From here on, only <see cref="Step"/> runs the leg solvers. They get their own settings back when
        /// the grounder is destroyed.
        /// </remarks>
        public bool Initialize()
        {
            _incomingPose.Restore();
            foreach (Leg leg in legs)
            {
                if (leg.solver != null)
                {
                    leg.solver.MeasureAgain();
                }
            }
            return TryInitialize(out _);
        }

        // Gives the reason when the setup is not valid.
        private bool TryInitialize(out string problem)
        {
            _initialized = false;
            if (!ValidateSetup(out problem))
            {
                return false;
            }
            for (int i = 0; i < legs.Count; i++)
            {
                // The first solve makes the solver check its own setup.
                if (!legs[i].solver.Solve())
                {
                    problem = $"Leg {i + 1}'s solver has a setup problem. See the solver's own message.";
                    return false;
                }
            }
            if (root == null)
            {
                root = transform;
            }
            _incomingPose.Clear();
            if (hips != null)
            {
                _incomingPose.Add(hips);
            }
            foreach (Leg leg in legs)
            {
                MeasureLeg(leg);
                foreach (Transform joint in leg.solver.ChainJoints)
                {
                    _incomingPose.Add(joint);
                }
                if (leg.toes != null)
                {
                    _incomingPose.Add(leg.toes);
                }
            }
            ClaimSolvers();
            _initializedRoot = root;
            _initializedHips = hips;
            _initialized = true;
            _contactAnimator = null;
            ResetState();
            return true;
        }

        private void MeasureLeg(Leg leg)
        {
            IReadOnlyList<Transform> joints = leg.solver.ChainJoints;
            bool isNew = leg.InitializedSolver != leg.solver || leg.Hip != joints[0];
            leg.InitializedSolver = leg.solver;
            leg.InitializedToes = leg.toes;
            leg.Hip = joints[0];
            leg.Knee = joints[1];
            leg.Ankle = joints[joints.Count - 1];
            leg.Length = 0f;
            for (int i = 1; i < joints.Count; i++)
            {
                leg.Length += Vector3.Distance(joints[i - 1].position, joints[i].position);
            }
            if (!leg.IsCalibrated)
            {
                CalibrateLeg(leg, false);
            }
            if (isNew)
            {
                // Later only Step updates this, because a leg that is measured again can be in mid-stride.
                Vector3 bend = Vector3.ProjectOnPlane(leg.Knee.position - leg.Hip.position, leg.Ankle.position - leg.Hip.position);
                Vector3 direction = root.forward;
                if (bend.sqrMagnitude > 1e-6f * leg.Length * leg.Length)
                {
                    direction = bend;
                }
                leg.BendLocal = Quaternion.Inverse(leg.Hip.rotation) * direction.normalized;
            }
        }

        // True before the first Step, and when the setup changed or lost an object since. An Inspector edit
        // of the Legs list replaces every Leg, so the new ones are not measured yet.
        private bool NeedsInitialization()
        {
            bool isRootMissing = root == null;
            if (!_initialized || isRootMissing || root != _initializedRoot || hips != _initializedHips || legs.Count == 0)
            {
                return true;
            }
            foreach (Leg leg in legs)
            {
                if (!HasValidJoints(leg) || leg.solver != leg.InitializedSolver || leg.toes != leg.InitializedToes)
                {
                    return true;
                }
                // A script gave the solver other joints or another Reference Pose.
                if (!leg.solver.IsInitialized)
                {
                    return true;
                }
            }
            return false;
        }

        /// <summary>Clears smoothing and foot locks. Call it after a teleport.</summary>
        public void ResetState()
        {
            _reachMargin = 0f;
            _hasMotionHeight = false;
            _motionVelocity = 0f;
            _hipsOffset = 0f;
            _hipsVelocity = 0f;
            _hipsTarget = 0f;
            _reachDrop = 0f;
            _reachDropVelocity = 0f;
            _riseSpeed = 0f;
            _travelSpeed = 0f;
            _uphill = 0f;
            _hasLeadHeight = false;
            HipsOffset = 0f;
            Transform basis = root != null ? root : transform;
            _previousRoot = basis.position;
            _travelDirection = basis.forward;
            _previousUp = basis.up;
            foreach (Leg leg in legs)
            {
                leg?.ResetState();
            }
        }

        private void LateUpdate()
        {
            if (updateMode == GrounderUpdateMode.LateUpdate)
            {
                Step(Time.deltaTime);
            }
        }

        /// <summary>Places the feet and hips on the ground and solves the legs.</summary>
        /// <param name="deltaTime">Time since the last Step, in seconds.</param>
        /// <remarks>
        /// Call it once per frame, after the animation. An invalid setup logs an error and disables the
        /// component.
        /// </remarks>
        public void Step(float deltaTime)
        {
            if (!isActiveAndEnabled)
            {
                return;
            }
            _incomingPose.Restore();
            if (NeedsInitialization() && !TryInitialize(out string problem))
            {
                Debug.LogError($"[OpenIK] Leg Grounder disabled: {problem}", this);
                enabled = false;
                return;
            }

            if (Weight <= 0f)
            {
                ResetState();
                return;
            }

            Vector3 up = root.up;
            // Stored heights use the previous up axis. Discard them when that axis changes.
            if (Vector3.Dot(up, _previousUp) < 0.9999f)
            {
                ResetState();
            }
            Vector3 moved = root.position - _previousRoot;
            Vector3 travel = Vector3.ProjectOnPlane(moved, up);
            float rise = Vector3.Dot(moved, up);
            if (travel.sqrMagnitude > 1e-8f && deltaTime > 0f)
            {
                _travelDirection = travel.normalized;
            }
            _previousRoot = root.position;
            _previousUp = up;
            // Capture sole geometry and plan every foot before hips correction moves the hierarchy.
            foreach (Leg leg in legs)
            {
                leg.IsSolved = leg.solver.Weight > 0f && leg.solver.Target != null;
                UpdateSoleGeometry(leg);
            }

            ReadContactCurves();
            foreach (Leg leg in legs)
            {
                PlanFoot(leg, up, deltaTime);
            }
            foreach (Leg leg in legs)
            {
                UpdateTrailing(leg, up, deltaTime);
            }

            PlaceHips(up, travel, rise, deltaTime);

            foreach (Leg leg in legs)
            {
                SolveLeg(leg, up, deltaTime);
            }
            _incomingPose.RecordResult();
        }

        // The Animator with the contact curves, or null when there is none.
        internal Animator FindContactAnimator()
        {
            if (animator != null)
            {
                return animator;
            }
            Transform basis = root != null ? root : transform;
            return basis.GetComponent<Animator>();
        }

        // Read each leg's contact curve, or -1 without one. Lookups are cached until the Animator, its
        // controller, or a parameter name changes. Small overshoots past 0 and 1 are clamped, so they never
        // read as a missing curve.
        private void ReadContactCurves()
        {
            Animator source = null;
            if (contactSource == ContactSource.ContactCurves)
            {
                source = FindContactAnimator();
            }
            if (source == null || !source.isInitialized)
            {
                foreach (Leg leg in legs)
                {
                    leg.CurveContact = -1f;
                }
                return;
            }

            bool refreshParameters = source != _contactAnimator || source.runtimeAnimatorController != _contactController;
            foreach (Leg leg in legs)
            {
                if (leg.ResolvedContactParameter != leg.contactParameter)
                {
                    refreshParameters = true;
                }
            }
            if (refreshParameters)
            {
                _contactAnimator = source;
                _contactController = source.runtimeAnimatorController;
                AnimatorControllerParameter[] parameters = source.parameters;
                foreach (Leg leg in legs)
                {
                    leg.ResolvedContactParameter = leg.contactParameter;
                    leg.ContactHash = 0;
                    if (!string.IsNullOrEmpty(leg.contactParameter))
                    {
                        leg.ContactHash = Animator.StringToHash(leg.contactParameter);
                    }
                    leg.HasContactCurve = !string.IsNullOrEmpty(leg.contactParameter)
                        && Array.Exists(parameters, p => p.nameHash == leg.ContactHash && p.type == AnimatorControllerParameterType.Float);
                }
            }

            foreach (Leg leg in legs)
            {
                float value = leg.HasContactCurve ? source.GetFloat(leg.ContactHash) : -1f;
                leg.CurveContact = value < NoContactCurve ? -1f : Mathf.Clamp01(value);
            }
        }

        // Show the last planned goal and support while playing. These are not the applied solver pose.
        private void OnDrawGizmosSelected()
        {
            if (!Application.isPlaying)
            {
                return;
            }

            foreach (Leg leg in legs)
            {
                if (leg.Ankle == null)
                {
                    continue;
                }

                // Draw the ankle goal with its ground normal, and the ground point that carries the foot.
                Gizmos.color = Color.Lerp(Color.yellow, Color.green, leg.ContactWeight);
                Gizmos.DrawWireSphere(leg.GoalPosition, 0.04f);
                Gizmos.DrawLine(leg.GoalPosition, leg.GoalPosition + leg.GroundNormal * 0.2f);
                if (leg.HasSupport)
                {
                    Gizmos.DrawWireSphere(leg.SupportPoint, 0.015f);
                }
            }
        }
    }
}
