using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Serialization;

namespace OpenIK
{
    /// <summary>Points an object, such as a head or a weapon, at a target by turning the joints that carry it.</summary>
    /// <remarks>
    /// To set it up from a script, assign AimTransform, call SetChain, and assign Target. The first solve
    /// measures joint limits from the pose at that moment, unless ReferencePose is assigned.
    /// </remarks>
    [AddComponentMenu("OpenIK/Aim IK Solver", 5)]
    public class AimIKSolver : OpenIKSolverBase
    {
        /// <summary>A joint that turns to aim, and its share of the turn.</summary>
        [Serializable]
        public sealed class AimJoint
        {
            [Tooltip("The joint to turn. It must be the Aim Transform or one of its ancestors.")]
            public Transform transform;
            [Tooltip("This joint's share of the turn, relative to the other joints. At zero, the joint keeps its local rotation.")]
            [Range(0f, 1f)] public float weight = 1f;

            /// <summary>Creates an entry for one joint.</summary>
            /// <param name="transform">The joint to turn: AimTransform or one of its ancestors.</param>
            /// <param name="weight">The joint's share of the turn, from 0 to 1.</param>
            public AimJoint(Transform transform, float weight = 1f)
            {
                this.transform = transform;
                this.weight = Mathf.Clamp01(weight);
            }
        }

        [Header("Aim")]
        [Tooltip("The object to aim at. Only its position matters.")]
        [SerializeField] private Transform target;
        [Tooltip("The transform that points at the target, such as a head or a muzzle. It must be the last joint or a descendant of it.")]
        [SerializeField] private Transform aimTransform;
        [Tooltip("The joints that turn, from root to tip. You can skip transforms in between.")]
        [FormerlySerializedAs("bones")]
        [SerializeField] private List<AimJoint> joints = new();
        [Tooltip("The direction that points at the target, in the Aim Transform's local space.")]
        [SerializeField] private Vector3 aimAxis = Vector3.forward;

        [Header("Solving")]
        [Tooltip("The largest aim error that counts as converged, in degrees.")]
        [Min(0f)] [SerializeField] private float tolerance = 0.1f;
        [Tooltip("The furthest that the aim turns from the incoming pose, in degrees. When the target goes behind, the aim turns back instead of flipping sides. At 180, there is no limit.")]
        [Range(0f, 180f)] [SerializeField] private float maxAimAngle = 180f;

        [Header("Roll")]
        [Tooltip("Optional. Controls roll: the solver turns Pole Axis toward this object, around the aim direction.")]
        [SerializeField] private Transform poleTarget;
        [Tooltip("The Aim Transform's local axis that turns toward Pole Target, usually its up axis. An axis parallel to Aim Axis has no effect.")]
        [SerializeField] private Vector3 poleAxis = Vector3.up;
        [Tooltip("How far to roll toward Pole Target. At zero, the roll comes from aiming alone.")]
        [Range(0f, 1f)] [SerializeField] private float poleWeight = 1f;

        // Turns below this angle, in degrees, end the solve.
        private const float MinTurn = 1e-3f;
        // From this target angle on, in degrees, the aim turns back to the starting direction.
        private const float TurnBackAngle = 120f;

        // Working values of one joint during a solve.
        private struct JointState
        {
            public float Weight;
            // Position relative to the joint before it, in that joint's rotation.
            public Vector3 Offset;
            public bool IsHinge;
            // In the joint's local space.
            public Vector3 HingeAxis;
            // False until the solve moved a joint that starts outside its limits back inside.
            public bool IsWithinLimits;
        }

        private JointState[] _states = Array.Empty<JointState>();
        // The part of each joint's last turn toward the goal, and of its last roll toward the pole, that its
        // limits allowed, from 0 to 1. A joint that cannot turn further can often still roll.
        private float[] _aimFreedom = Array.Empty<float>();
        private float[] _rollFreedom = Array.Empty<float>();
        private Vector3 _aimOffset, _localForward, _localUp;
        private Vector3 _startForward, _startUp, _polePosition;
        private bool _usePole;

        /// <summary>The object to aim at. Only its position matters. Without one, the solver does nothing.</summary>
        public Transform Target { get => target; set => target = value; }

        /// <summary>The transform that points at the target: the last joint or a descendant of it.</summary>
        public Transform AimTransform { get => aimTransform; set => aimTransform = value; }

        /// <summary>The direction that points at the target, in AimTransform's local space. Must not be zero.</summary>
        public Vector3 AimAxis { get => aimAxis; set => aimAxis = value; }

        /// <summary>AimTransform's local axis that turns toward PoleTarget. An axis parallel to AimAxis has no effect.</summary>
        public Vector3 PoleAxis { get => poleAxis; set => poleAxis = value; }

        /// <summary>Optional object that controls roll. The solver turns PoleAxis toward it, around the aim direction.</summary>
        public Transform PoleTarget { get => poleTarget; set => poleTarget = value; }

        /// <summary>How far to roll toward PoleTarget, from 0 to 1. At 0, the roll comes from aiming alone.</summary>
        public float PoleWeight { get => poleWeight; set => poleWeight = Mathf.Clamp01(value); }

        /// <summary>The largest aim error that counts as converged, in degrees. Roll does not count.</summary>
        public float Tolerance { get => tolerance; set => tolerance = Mathf.Max(0f, value); }

        /// <summary>The furthest that the aim turns from the incoming pose, in degrees. At 180, there is no limit.</summary>
        public float MaxAimAngle { get => maxAimAngle; set => maxAimAngle = Mathf.Clamp(value, 0f, 180f); }

        /// <summary>The joints that turn, from root to tip. You can change their weights here. To change the joints, call SetChain.</summary>
        public IReadOnlyList<AimJoint> Joints => joints;

        /// <summary>Replaces the joints and gives each a weight of 1. The next solve measures the new chain.</summary>
        /// <param name="transforms">AimTransform or its ancestors, from root to tip.</param>
        /// <exception cref="ArgumentNullException">Thrown when transforms is null.</exception>
        public void SetChain(IReadOnlyList<Transform> transforms)
        {
            if (transforms == null)
            {
                throw new ArgumentNullException(nameof(transforms));
            }
            joints.Clear();
            for (int i = 0; i < transforms.Count; i++)
            {
                joints.Add(new AimJoint(transforms[i]));
            }
            ResetInitialization();
        }

        protected override string SolverName => "Aim IK Solver";
        protected override bool WritesEndRotation => true;
        protected override bool SupportsSliderTranslation => false;
        private protected override bool IsConfigured => aimTransform || joints.Count > 0;
        private protected override bool TracksIncomingPose => true;
        // Without a limit, continue from the last result so the aim can follow a target all the way around.
        private protected override bool StartsFromIncomingPose => maxAimAngle < 180f;

        protected override bool HasGoal
        {
            get
            {
                if (!target || !aimTransform || !ValidAxis(aimAxis) || Chain.Count == 0 || Chain.Count != joints.Count)
                {
                    return false;
                }
                Transform previous = null;
                for (int i = 0; i < Chain.Count; i++)
                {
                    Transform joint = Chain.Joints[i].Transform;
                    if (!joint || joint != joints[i]?.transform)
                    {
                        return false;
                    }
                    bool hierarchyChanged;
                    if (i == 0)
                    {
                        hierarchyChanged = joint.parent != Chain.RootParentTransform;
                    }
                    else
                    {
                        hierarchyChanged = joint == previous || !joint.IsChildOf(previous);
                    }
                    if (hierarchyChanged)
                    {
                        return false;
                    }
                    previous = joint;
                }
                return aimTransform.IsChildOf(previous);
            }
        }

        private void OnValidate()
        {
            if (Chain.Count != joints.Count)
            {
                ResetInitialization();
            }
            else
            {
                for (int i = 0; i < joints.Count; i++)
                {
                    if (Chain.Joints[i].Transform != joints[i]?.transform)
                    {
                        ResetInitialization();
                        break;
                    }
                }
            }
        }

        private static bool ValidAxis(Vector3 axis)
        {
            float lengthSquared = axis.sqrMagnitude;
            return lengthSquared > 1e-10f && !float.IsInfinity(lengthSquared);
        }

        protected override bool ValidateSetup()
        {
            if (ValidateSetup(out string problem))
            {
                return true;
            }
            Debug.LogError($"[OpenIK] {SolverName} disabled: {problem}", this);
            enabled = false;
            return false;
        }

        // Gives the first setup problem, or an empty string. A missing Target only pauses the solver.
        internal bool ValidateSetup(out string problem)
        {
            problem = "Assign the Aim Transform.";
            if (!aimTransform)
            {
                return false;
            }
            problem = "Aim Axis must be finite and nonzero.";
            if (!ValidAxis(aimAxis))
            {
                return false;
            }
            problem = "Add at least one joint.";
            if (joints.Count == 0)
            {
                return false;
            }
            problem = "Joints must be the Aim Transform or its ancestors, each listed once, from root to tip.";
            Transform previous = null;
            foreach (AimJoint entry in joints)
            {
                Transform joint = entry?.transform;
                if (!joint || !aimTransform.IsChildOf(joint))
                {
                    return false;
                }
                bool isBelowPrevious = !previous || (joint != previous && joint.IsChildOf(previous));
                if (!isBelowPrevious)
                {
                    return false;
                }
                previous = joint;
            }
            problem = string.Empty;
            return true;
        }

        protected override void BuildChain(SolverChain chain)
        {
            var transforms = new Transform[joints.Count];
            for (int i = 0; i < transforms.Length; i++)
            {
                transforms[i] = joints[i].transform;
            }
            chain.Initialize(transforms);
            _states = new JointState[joints.Count];
            _aimFreedom = new float[joints.Count];
            _rollFreedom = new float[joints.Count];
        }

        protected override bool IsConverged(in SolveResult result) => result.Error <= tolerance;
        protected override float ComputeActualPositionError() => float.NaN;
        protected override float ComputeActualOrientationError()
        {
            aimTransform.GetPositionAndRotation(out Vector3 origin, out Quaternion rotation);
            return AimError(origin, rotation * aimAxis, target.position);
        }

        protected override SolveResult SolveChain()
        {
            Vector3 targetPosition = target.position;
            ReadAttachment();
            float totalWeight = ReadJoints();
            GetAim(out Vector3 origin, out _startForward, out _startUp);
            if (totalWeight <= 0f || MaxIterations == 0)
            {
                return new SolveResult(0, AimError(origin, _startForward, targetPosition));
            }

            Vector3 goal = LimitGoal(targetPosition);
            int iteration = 0;
            bool turned;
            do
            {
                turned = TurnJoints(goal);
                iteration++;
            }
            while (turned && iteration < MaxIterations && !IsAimedAt(goal));

            GetAim(out origin, out Vector3 forward, out _);
            return new SolveResult(iteration, AimError(origin, forward, targetPosition));
        }

        // Reads the Aim Transform relative to the last joint. It can move between solves.
        private void ReadAttachment()
        {
            Transform end = Chain.Joints[Chain.Count - 1].Transform;
            end.GetPositionAndRotation(out Vector3 endPosition, out Quaternion endRotation);
            aimTransform.GetPositionAndRotation(out Vector3 aimPosition, out Quaternion aimRotation);
            Quaternion inverse = Quaternion.Inverse(endRotation);
            Quaternion localRotation = inverse * aimRotation;
            _aimOffset = inverse * (aimPosition - endPosition);
            _localForward = localRotation * aimAxis.normalized;
            _localUp = localRotation * poleAxis.normalized;
            _usePole = poleTarget && poleWeight > 0f && ValidAxis(poleAxis)
                && Vector3.Cross(_localForward, _localUp).sqrMagnitude > 1e-8f;
            if (_usePole)
            {
                _polePosition = poleTarget.position;
            }
        }

        // Returns the total weight of the joints that can turn.
        private float ReadJoints()
        {
            float totalWeight = 0f;
            for (int i = 0; i < Chain.Count; i++)
            {
                SolverJoint joint = Chain.Joints[i];
                SolverJoint parent = i > 0 ? Chain.Joints[i - 1] : null;
                var state = new JointState();
                if (parent != null)
                {
                    Vector3 offset = joint.SolverPosition - parent.SolverPosition;
                    state.Offset = Quaternion.Inverse(parent.SolverRotation) * offset;
                }
                int axisCount = joint.Angular.DofCount;
                if (axisCount > 0)
                {
                    state.Weight = Mathf.Clamp01(joints[i].weight);
                }
                if (axisCount == 1)
                {
                    var context = new IJacobianDofProvider.Context(joint, parent);
                    Vector3 worldAxis = joint.Angular.GetDofAxisWorld(0, context);
                    state.IsHinge = true;
                    state.HingeAxis = Quaternion.Inverse(joint.SolverRotation) * worldAxis;
                }
                totalWeight += state.Weight;
                _states[i] = state;
                _aimFreedom[i] = 1f;
                _rollFreedom[i] = 1f;
            }
            return totalWeight;
        }

        // Returns the point to aim at, no further than Max Aim Angle from the starting aim. A target far
        // behind brings the aim back to the start, so it does not flip sides when the target passes behind.
        private Vector3 LimitGoal(Vector3 targetPosition)
        {
            if (maxAimAngle >= 180f)
            {
                return targetPosition;
            }
            GetAim(out Vector3 origin, out Vector3 forward, out Vector3 up);
            Vector3 pivot = Chain.Joints[Chain.Count - 1].SolverPosition;
            Vector3 toTarget = targetPosition - pivot;
            Vector3 aimPoint = GetAimPoint(origin - pivot, forward, toTarget.magnitude);
            float angle = GetTurn(aimPoint, toTarget, up, out Vector3 axis);

            float allowedAngle = maxAimAngle;
            float turnBackAngle = Mathf.Max(maxAimAngle, TurnBackAngle);
            if (angle > turnBackAngle)
            {
                float remaining = (180f - angle) / (180f - turnBackAngle);
                allowedAngle *= Mathf.Sin(remaining * Mathf.PI * 0.5f);
            }
            if (angle <= allowedAngle)
            {
                return targetPosition;
            }
            return pivot + Quaternion.AngleAxis(allowedAngle, axis) * aimPoint;
        }

        private bool IsAimedAt(Vector3 goal)
        {
            GetAim(out Vector3 origin, out Vector3 forward, out Vector3 up);
            bool aimed = AimError(origin, forward, goal) <= tolerance;
            return aimed && Mathf.Abs(PoleError(origin, forward, up)) <= tolerance;
        }

        // Turns every joint once, from root to tip. Returns false when no joint moved.
        private bool TurnJoints(Vector3 goal)
        {
            bool turned = false;
            for (int i = 0; i < Chain.Count; i++)
            {
                if (_states[i].Weight > 0f)
                {
                    bool aimed = TurnTowardGoal(i, goal);
                    bool rolled = _usePole && TurnTowardPole(i);
                    turned = turned || aimed || rolled;
                }
            }
            return turned;
        }

        private bool TurnTowardGoal(int index, Vector3 goal)
        {
            GetAim(out Vector3 origin, out Vector3 forward, out Vector3 up);
            SolverJoint joint = Chain.Joints[index];
            Vector3 toOrigin = origin - joint.SolverPosition;
            Vector3 toGoal = goal - joint.SolverPosition;
            if (!_states[index].IsHinge)
            {
                Vector3 aimPoint = GetAimPoint(toOrigin, forward, toGoal.magnitude);
                float angle = GetTurn(aimPoint, toGoal, up, out Vector3 axis);
                return Turn(index, axis, angle * GetShare(index, axis, _aimFreedom), _aimFreedom);
            }

            // Seen along its axis, a hinge can line up the aim with the goal. Other joints do the rest.
            Vector3 hingeAxis = joint.SolverRotation * _states[index].HingeAxis;
            Vector3 aimAcross = Vector3.ProjectOnPlane(forward, hingeAxis).normalized;
            Vector3 goalAcross = Vector3.ProjectOnPlane(toGoal, hingeAxis);
            Vector3 aimPointAcross = GetAimPoint(
                Vector3.ProjectOnPlane(toOrigin, hingeAxis), aimAcross, goalAcross.magnitude);
            float hingeAngle = GetTurn(aimPointAcross, goalAcross, hingeAxis, out Vector3 turnAxis);
            Vector3 aimTurnAxis = Vector3.ProjectOnPlane(hingeAxis, forward).normalized;
            return Turn(index, turnAxis, hingeAngle * GetShare(index, aimTurnAxis, _aimFreedom), _aimFreedom);
        }

        private bool TurnTowardPole(int index)
        {
            GetAim(out Vector3 origin, out Vector3 forward, out Vector3 up);
            float roll = PoleError(origin, forward, up) * GetShare(index, forward, _rollFreedom);
            if (!_states[index].IsHinge)
            {
                return Turn(index, forward, roll, _rollFreedom);
            }
            Vector3 hingeAxis = Chain.Joints[index].SolverRotation * _states[index].HingeAxis;
            return Turn(index, hingeAxis, roll * Vector3.Dot(hingeAxis, forward), _rollFreedom);
        }

        // Returns the part of a turn around the axis that a joint makes now. The joints after it make the
        // rest, in proportion to their weights. This lets a chain without limits aim in one iteration.
        // A joint that can still move also takes over the part of the joints that a limit stopped.
        private float GetShare(int index, Vector3 axis, float[] freedom)
        {
            float own = GetInfluence(index, axis);
            float total = own;
            for (int i = index + 1; i < _states.Length; i++)
            {
                float takenOver = freedom[index] * (1f - freedom[i]);
                total += GetInfluence(i, axis) * (1f - takenOver);
            }
            return total > 0f ? own / total : 0f;
        }

        // A hinge counts only as far as it can turn around the axis.
        private float GetInfluence(int index, Vector3 axis)
        {
            float influence = _states[index].Weight;
            if (_states[index].IsHinge)
            {
                Vector3 hingeAxis = Chain.Joints[index].SolverRotation * _states[index].HingeAxis;
                float alignment = Vector3.Dot(hingeAxis, axis);
                influence *= alignment * alignment;
            }
            return influence;
        }

        // Turns a joint as far as its limits allow, and records its freedom. Returns false when it did not move.
        private bool Turn(int index, Vector3 axis, float angle, float[] freedom)
        {
            if (Mathf.Abs(angle) < MinTurn)
            {
                if (_states[index].IsWithinLimits)
                {
                    return false;
                }
                angle = 0f;
            }
            SolverJoint joint = Chain.Joints[index];
            Quaternion desired = Quaternion.AngleAxis(angle, axis) * joint.SolverRotation;
            // Use the desired rotation as the twist source so ball sockets can twist toward the target.
            Quaternion rotation = joint.ClampRotation(Chain.GetParentSolverRotation(index), desired, desired);
            _states[index].IsWithinLimits = true;
            freedom[index] = 1f;
            if (!rotation.Equals(desired))
            {
                float askedAngle = Mathf.Abs(angle);
                float stoppedAngle = Quaternion.Angle(rotation, desired);
                freedom[index] = stoppedAngle < askedAngle ? 1f - stoppedAngle / askedAngle : 0f;
            }
            return SetRotation(index, rotation);
        }

        // Sets a joint's rotation and carries the joints after it along. Returns false when it did not move.
        private bool SetRotation(int index, Quaternion rotation)
        {
            SolverJoint joint = Chain.Joints[index];
            Quaternion turn = rotation * Quaternion.Inverse(joint.SolverRotation);
            float sine = new Vector3(turn.x, turn.y, turn.z).magnitude;
            if (sine < MinTurn * 0.5f * Mathf.Deg2Rad)
            {
                return false;
            }
            joint.SolverRotation = Quaternion.Normalize(rotation);
            // Use the joint offsets from the start of the solve. They include uniform scale and the current
            // pose of any transforms between two joints.
            for (int i = index + 1; i < Chain.Count; i++)
            {
                SolverJoint previous = Chain.Joints[i - 1];
                SolverJoint current = Chain.Joints[i];
                current.SolverRotation = Quaternion.Normalize(turn * current.SolverRotation);
                current.SolverPosition = previous.SolverPosition + previous.SolverRotation * _states[i].Offset;
            }
            return true;
        }

        private void GetAim(out Vector3 origin, out Vector3 forward, out Vector3 up)
        {
            SolverJoint end = Chain.Joints[Chain.Count - 1];
            origin = end.SolverPosition + end.SolverRotation * _aimOffset;
            forward = end.SolverRotation * _localForward;
            up = end.SolverRotation * _localUp;
        }

        // Returns the point on the aim line at a distance from the pivot, so turning around the pivot can move
        // it onto the goal. A line that stays further away returns its nearest point.
        private static Vector3 GetAimPoint(Vector3 toOrigin, Vector3 forward, float distance)
        {
            float along = Vector3.Dot(toOrigin, forward);
            float discriminant = along * along + distance * distance - toOrigin.sqrMagnitude;
            float travel = Mathf.Sqrt(Mathf.Max(discriminant, 0f)) - along;
            return toOrigin + forward * travel;
        }

        // Returns the turn between two directions, in degrees. Opposite directions turn around the up direction.
        private static float GetTurn(Vector3 from, Vector3 to, Vector3 up, out Vector3 axis)
        {
            from = from.normalized;
            to = to.normalized;
            axis = Vector3.Cross(from, to);
            float sine = axis.magnitude;
            float cosine = Vector3.Dot(from, to);
            if (sine > 1e-6f)
            {
                axis /= sine;
            }
            else
            {
                axis = up;
                Vector3.OrthoNormalize(ref from, ref axis);
            }
            return Mathf.Atan2(sine, cosine) * Mathf.Rad2Deg;
        }

        private float PoleError(Vector3 origin, Vector3 forward, Vector3 up)
        {
            if (!_usePole)
            {
                return 0f;
            }
            Vector3 pole = Vector3.ProjectOnPlane(_polePosition - origin, forward);
            Quaternion aimRotation = Quaternion.FromToRotation(_startForward, forward);
            Vector3 transportedUp = Vector3.ProjectOnPlane(aimRotation * _startUp, forward);
            Vector3 currentUp = Vector3.ProjectOnPlane(up, forward);
            if (pole.sqrMagnitude < 1e-8f || transportedUp.sqrMagnitude < 1e-8f || currentUp.sqrMagnitude < 1e-8f)
            {
                return 0f;
            }
            float angle = Vector3.SignedAngle(transportedUp, pole, forward) * Mathf.Clamp01(poleWeight);
            Vector3 desiredUp = Quaternion.AngleAxis(angle, forward) * transportedUp;
            return Vector3.SignedAngle(currentUp, desiredUp, forward);
        }

        private static float AimError(Vector3 origin, Vector3 forward, Vector3 targetPosition)
        {
            Vector3 direction = targetPosition - origin;
            if (direction.sqrMagnitude < 1e-10f)
            {
                return float.PositiveInfinity;
            }
            // Vector3.Angle returns zero for angles below about 0.03 degrees.
            float sine = Vector3.Cross(forward, direction).magnitude;
            return Mathf.Atan2(sine, Vector3.Dot(forward, direction)) * Mathf.Rad2Deg;
        }
    }
}
