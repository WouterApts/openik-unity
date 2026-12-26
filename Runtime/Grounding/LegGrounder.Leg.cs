using System;
using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        /// <summary>One leg of a Leg Grounder: its setup and the results of the last Step.</summary>
        [Serializable]
        public class Leg
        {
            /// <summary>The leg's solver, with joints from hip to ankle. The grounder moves its Target and runs it.</summary>
            [Tooltip("The leg's solver, with joints from hip to ankle. The Leg Grounder moves its Target and runs it.")]
            public SingleChainSolverBase solver;

            /// <summary>Optional toe bone below the ankle. Recalibrate after changing it.</summary>
            [Tooltip("Optional toe bone. The toes bend up onto steps, and the heel lifts about the toe joint.")]
            public Transform toes;

            /// <summary>Moves the knee pole so the knee bends as in the animation. Two Bone solvers only.</summary>
            [Tooltip("Moves the knee pole so the knee bends as in the animation. Needs a Two Bone solver with a knee pole.")]
            public bool animateKneePole;

            /// <summary>Animator float parameter with this leg's contact curve: 1 while the foot is planted, 0 while it swings.</summary>
            [Tooltip("Animator float parameter with this leg's contact curve: 1 while the foot is planted, 0 while it swings. Create Contact Curves fills it in.")]
            public string contactParameter;

            /// <summary>Ankle height above the sole, in ankle-local units.</summary>
            [Tooltip("Ankle height above the sole, in the ankle's local units.")]
            [Min(0f)] public float ankleHeight = 0.1f;

            /// <summary>Sole length behind the ankle, in ankle-local units.</summary>
            [Tooltip("Sole length behind the ankle, in the ankle's local units.")]
            [Min(0f)] public float heelLength = 0.08f;

            /// <summary>Sole length in front of the ankle, to the tip of the toes, in ankle-local units.</summary>
            [Tooltip("Sole length in front of the ankle, to the tip of the toes, in the ankle's local units.")]
            [Min(0f)] public float toeLength = 0.2f;

            /// <summary>Sole width, in ankle-local units. At 0, only the center line of the sole checks the ground.</summary>
            [Tooltip("Sole width, in the ankle's local units. At zero, only the center line of the sole checks the ground.")]
            [Min(0f)] public float width = 0.1f;

            /// <summary>Sole rotation relative to the ankle, in degrees. Z points to the toes, Y up to the ankle.</summary>
            [Tooltip("Sole rotation relative to the ankle, in degrees. Z points to the toes, Y up to the ankle.")]
            public Vector3 footRotation;

            // Set by calibration: the toe joint's position and rest rotation relative to the ankle.
            [SerializeField, HideInInspector] private bool calibrated;
            [SerializeField, HideInInspector] internal Vector3 CalibratedToeHinge;
            [SerializeField, HideInInspector] internal Quaternion ToeRest = Quaternion.identity;

            /// <summary>True once the foot has been measured. Initialize measures an uncalibrated foot from the current pose.</summary>
            public bool IsCalibrated
            {
                get => calibrated;
                internal set => calibrated = value;
            }

            /// <summary>How planted the foot is, from 0 (swinging) to 1 (planted).</summary>
            /// <remarks>
            /// Comes from ContactOverride, the contact curve, or the sole height, in that order. It describes
            /// the animation, not whether the solved foot touches the ground.
            /// </remarks>
            public float ContactWeight { get; internal set; }

            /// <summary>Sets Contact Weight from a script, from 0 to 1. A negative value, the default, turns it off.</summary>
            /// <remarks>Set it before Step. Foot locking uses this value when deciding when to plant and release.</remarks>
            public float ContactOverride { get; set; } = -1f;

            // Contact curve lookup and its last value, -1 without a curve.
            internal float CurveContact = -1f;
            internal int ContactHash;
            internal string ResolvedContactParameter;
            internal bool HasContactCurve;

            /// <summary>True when the sole probes found ground in the last Step. A swinging foot can have support too.</summary>
            public bool HasSupport { get; internal set; }

            /// <summary>The probe hit that sets the ankle height. Valid only while HasSupport is true.</summary>
            public Vector3 SupportPoint { get; internal set; }

            /// <summary>The ground normal the foot tilts toward, limited to Max Foot Angle.</summary>
            public Vector3 GroundNormal { get; internal set; } = Vector3.up;

            /// <summary>The planned ankle height change along Root's up axis, in meters, before Weight.</summary>
            public float Offset { get; internal set; }

            /// <summary>The smoothed ground height under the foot, as a world height along Root's up axis, in meters.</summary>
            public float GroundHeight { get; internal set; }

            /// <summary>How far the foot trails behind its hip, from 0 at Trailing Start to 1 at Fully Trailing. Smoothed.</summary>
            public float Trailing { get; internal set; }

            /// <summary>Lets a planted foot leave the ground early instead of holding the hips down, from 0 to 1.</summary>
            /// <remarks>
            /// At 1, the leg no longer pulls the hips down or holds them on a ledge, and its goal rises within
            /// reach like a swinging foot. Set it before Step. While climbing, the grounder can also release
            /// a trailing foot. It uses the larger of the two and never changes this value.
            /// </remarks>
            public float Release
            {
                get => _release;
                set => _release = Mathf.Clamp01(value);
            }

            /// <summary>Leg length from hip to ankle along its joints, in meters. Measured by Initialize.</summary>
            public float Length { get; internal set; }

            private float _release;

            // Climbing state: how far the foot is planted without trailing, the release the grounder gives
            // it while climbing, and the largest of those releases since the foot was last planted.
            internal float Leading;
            internal float ClimbRelease;
            internal float PlantedRelease;

            // The release the grounder applies: Release from a script or the climbing release, whichever is larger.
            internal float EffectiveRelease => Mathf.Max(_release, ClimbRelease);

            // The ankle. Needs a solver with joints.
            internal Transform LastJoint => solver.ChainJoints[solver.ChainJoints.Count - 1];

            // The solver and toes this leg was measured with, and the solver's joints.
            internal SingleChainSolverBase InitializedSolver;
            internal Transform InitializedToes;
            internal Transform Hip, Knee, Ankle;

            // False in a Step in which the solver has no Weight or no Target. The leg then keeps its incoming
            // pose, and the hips do not follow it.
            internal bool IsSolved;

            // Last clear knee bend direction, in hip space. Used while the leg is too straight to show one.
            internal Vector3 BendLocal;

            // Keeps the knee pole steady while the leg is nearly straight.
            internal float SwivelOffset;
            internal Vector3 PreviousBend;
            internal bool HasPreviousBend;

            // Foot axes in ankle space: Z to the toes, Y up out of the sole.
            internal Quaternion FootFrame = Quaternion.identity;

            // World meters per ankle-local unit along the foot.
            internal float FootScale;

            // Sole geometry for this frame, all in world meters.
            internal Vector3 ToeHinge;
            internal float ToeHingeDistance = float.PositiveInfinity;
            internal Vector3[] Sole = Array.Empty<Vector3>();
            internal float[] SoleLongitudes = Array.Empty<float>();

            // Extra toe bend onto higher ground, in degrees.
            internal float ToeLift;

            // Toe bend in the animation, in degrees, positive with the toes up.
            internal float AnimatedToeBend;

            // Heel lift of a trailing planted foot, in degrees.
            internal float HeelLift, HeelLiftVelocity;

            // Front center of the sole. A foot without a toe bone pivots here when its heel lifts.
            internal Vector3 SoleTip;

            // Ankle positions before the hips move, this Step and the last.
            internal Vector3 AnimatedAnkle, PreviousAnkle;
            internal Vector3 ProbeAnkle;
            internal FootLock Lock;

            internal Vector3 PlannedAnkle(Vector3 up) => ProbeAnkle + up * Offset;
            internal bool HasPreviousAnkle;

            // Ground height relative to the Root plane.
            internal float Terrain;
            internal bool HasGroundHeight;

            // Smoothed support, split into the ground plane height and the sole's extra height above it,
            // so foot roll does not lag.
            internal float PlaneHeight, PlaneHeightVelocity, Residual, ResidualVelocity;

            // Smoothed rotation from Root's up axis to GroundNormal.
            internal Quaternion Tilt = Quaternion.identity;

            // The ankle goal sent to the solver's Target, and the planned ankle rotation.
            internal Vector3 GoalPosition;
            internal Quaternion GoalRotation;

            // Clear motion and smoothing history. Keep calibration, ContactOverride, and Release.
            internal void ResetState()
            {
                Leading = 0f;
                ClimbRelease = 0f;
                PlantedRelease = 0f;
                Lock = default;
                HasPreviousAnkle = false;
                HasGroundHeight = false;
                SwivelOffset = 0f;
                HasPreviousBend = false;
                PlaneHeightVelocity = 0f;
                ResidualVelocity = 0f;
                Terrain = 0f;
                Tilt = Quaternion.identity;
                ToeLift = 0f;
                AnimatedToeBend = 0f;
                Trailing = 0f;
                HeelLift = 0f;
                HeelLiftVelocity = 0f;
                Offset = 0f;
                ContactWeight = 0f;
                HasSupport = false;
                SupportPoint = Vector3.zero;
                GroundNormal = Vector3.up;
                GoalPosition = Vector3.zero;
            }
        }
    }
}
