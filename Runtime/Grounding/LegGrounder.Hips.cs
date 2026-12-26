using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // The hips come down toward a lower target in this fraction of Hips Smooth Time.
        private const float DropSmoothFraction = 0.5f;

        // The extra hips drop for legs that cannot reach eases in this fraction
        // of Hips Smooth Time, so a leg overstretches only briefly.
        private const float ReachSmoothFraction = 0.25f;

        // Ground tilted at least FullSlope degrees under every foot counts as a slope, where the hips follow
        // the ground under Root. Up to LevelSlope, as on stairs, they follow the lowest foot. In between
        // they blend.
        private const float LevelSlope = 4f, FullSlope = 10f;

        // A foot within this fraction of its leg's length above the lowest foot counts as being on the
        // lowest foot's level.
        private const float LowestFootBand = 0.05f;

        // Plan the hips from the feet, adjust the plan for climbing, then smooth, keep planted legs within
        // reach, and move the hips. Travel and rise are Root's movement since the last step.
        private void PlaceHips(Vector3 up, Vector3 travel, float rise, float deltaTime)
        {
            HipsPlan plan = PlanHipsFromFeet(up, travel, rise, deltaTime);
            PlanClimb(ref plan);

            _hipsTarget = 0f;
            if (plan.HasLegs)
            {
                _hipsTarget = plan.Target;
                HoldHipsOnLedge(plan);
            }
            SmoothHipsOffset(plan.DropSmoothing, deltaTime);

            float planned = _hipsOffset + SmoothHipsMotion(plan);
            float reached = ReachableHipsOffset(up, planned, deltaTime, out float minimumDrop);
            if (!_hasMotionHeight || deltaTime > 0f)
            {
                SmoothReachDrop(planned - reached, deltaTime);
            }
            // A planted foot needs its drop at once, so do not wait for the smoothing.
            if (_reachDrop < minimumDrop)
            {
                _reachDrop = minimumDrop;
                _reachDropVelocity = 0f;
            }

            float offset = planned - _reachDrop;
            offset = Mathf.Max(offset, -maxHipsDrop) * Weight;
            HipsOffset = offset;
            if (hips != null)
            {
                hips.position += up * offset;
            }
        }

        // The hips target from the feet: the lowest foot on level ground and stairs, the ground under Root
        // on slopes. Swinging feet count, so the hips anticipate a lower step. Legs that are not solved do
        // not count.
        private HipsPlan PlanHipsFromFeet(Vector3 up, Vector3 travel, float rise, float deltaTime)
        {
            float lowest = float.PositiveInfinity;
            float slope = 1f;
            float length = 0f;
            float underRoot = 0f;
            int count = 0;
            Vector3 normal = Vector3.zero;
            float planeHeight = Vector3.Dot(root.position, up);
            foreach (Leg leg in legs)
            {
                if (!leg.IsSolved)
                {
                    continue;
                }
                lowest = Mathf.Min(lowest, leg.Terrain);
                float angle = 0f;
                if (leg.HasSupport)
                {
                    angle = Vector3.Angle(leg.GroundNormal, up);
                }
                slope = Mathf.Min(slope, Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(LevelSlope, FullSlope, angle)));
                normal += leg.GroundNormal;
                length += leg.Length;
                underRoot += GroundUnderRoot(leg, up) - planeHeight;
                count++;
            }

            var plan = new HipsPlan
            {
                DeltaTime = deltaTime,
                Up = up,
                Travel = travel,
                Rise = rise,
                PlaneHeight = planeHeight,
                HasLegs = count > 0,
                DropSmoothing = DropSmoothFraction,
                NormalSum = normal,
                MaxDrop = maxHipsDrop,
                MaxRise = maxStepHeight
            };
            if (count > 0)
            {
                length /= count;
                underRoot /= count;
                Vector3 lead = Vector3.ProjectOnPlane(_travelDirection, up).normalized * (slopeLookAhead * length);
                float ahead = 0f;
                if (normal.sqrMagnitude > 1e-8f)
                {
                    ahead = -Vector3.Dot(normal, lead) / Vector3.Dot(normal, up);
                }
                plan.LowestFoot = lowest;
                plan.SlopeAhead = ahead;
                plan.Slope = slope;
                plan.LevelTarget = lowest;
                plan.SlopeTarget = underRoot + Mathf.Min(0f, ahead);
                plan.Target = plan.Combine(plan.LevelTarget, plan.SlopeTarget);
            }
            return plan;
        }

        // When Root steps up a ledge while a planted foot is still on the lower level, cancel that rise at
        // once by shifting the smoothed offset itself, so the hips keep their height in the world.
        // Smoothing then eases them up. Rise from walking up a slope does not count.
        private void HoldHipsOnLedge(HipsPlan plan)
        {
            float slopeRise = 0f;
            if (plan.NormalSum.sqrMagnitude > 1e-8f)
            {
                slopeRise = -Vector3.Dot(plan.NormalSum, plan.Travel) / Vector3.Dot(plan.NormalSum, plan.Up);
            }
            float stepRise = (plan.Rise - slopeRise) * (1f - plan.Slope);
            if (stepRise <= 0f || plan.DeltaTime <= 0f)
            {
                return;
            }

            // A planted foot on the lowest level holds the hips, unless it is released.
            float holding = plan.StepHold;
            foreach (Leg leg in legs)
            {
                if (!leg.IsSolved || !leg.HasSupport)
                {
                    continue;
                }
                float aboveLowest = (leg.Terrain - plan.LowestFoot) / (LowestFootBand * leg.Length);
                float nearLowest = 1f - Mathf.SmoothStep(0f, 1f, aboveLowest);
                holding = Mathf.Max(holding, nearLowest * leg.ContactWeight * (1f - leg.EffectiveRelease));
            }
            _hipsOffset = Mathf.Max(_hipsOffset - stepRise * holding, -maxHipsDrop);
        }

        // Smooth the hips toward their target. Lowering usually needs a faster response:
        // a delayed drop can overextend a leg, while a delayed rise only bends it more.
        private void SmoothHipsOffset(float dropSmoothing, float deltaTime)
        {
            float smoothTime = hipsSmoothTime;
            bool isDropping = _hipsTarget < _hipsOffset;
            if (isDropping)
            {
                smoothTime *= dropSmoothing;
            }
            if (deltaTime > 0f)
            {
                _hipsOffset = Mathf.SmoothDamp(_hipsOffset, _hipsTarget, ref _hipsVelocity, smoothTime, Mathf.Infinity, deltaTime);
            }
        }

        private float _reachMargin;
        private float _motionHeight;
        private float _motionVelocity;
        private bool _hasMotionHeight;

        // Carry the hips along a steady slope without passing small jolts from Root
        // through to the body. The ledge hold already handles discrete steps.
        private float SmoothHipsMotion(HipsPlan plan)
        {
            if (hipsMotionSmoothTime <= 0f || hips == null || !plan.HasLegs)
            {
                _reachMargin = 0f;
                _hasMotionHeight = false;
                return 0f;
            }

            if (plan.DeltaTime > 0f)
            {
                _reachMargin = plan.Travel.magnitude * hipsMotionSmoothTime * 0.5f / plan.DeltaTime;
            }
            float height = Vector3.Dot(hips.position - root.position, plan.Up);
            if (!_hasMotionHeight)
            {
                _hasMotionHeight = true;
                _motionHeight = height;
                _motionVelocity = 0f;
                return 0f;
            }
            if (plan.DeltaTime > 0f)
            {
                if (plan.Slope > 0f && plan.Travel.sqrMagnitude > 1e-8f)
                {
                    float rise = -Vector3.Dot(plan.NormalSum, plan.Travel) / Vector3.Dot(plan.NormalSum, plan.Up);
                    _motionHeight += (rise - plan.Rise) * plan.Slope;
                }
                _motionHeight = Mathf.SmoothDamp(_motionHeight, height, ref _motionVelocity,
                    hipsMotionSmoothTime, Mathf.Infinity, plan.DeltaTime);
            }

            float desired = _hipsOffset + (_motionHeight - height);
            float limited = Mathf.Clamp(desired, -maxHipsDrop, maxStepHeight);
            if (limited != desired)
            {
                _motionHeight = height + (limited - _hipsOffset);
                _motionVelocity = 0f;
            }
            return limited - _hipsOffset;
        }

        // Try heel lift first, then lower the hips by the largest correction a planted leg still needs.
        // Evaluate every leg at the same smoothed hips offset so the result does not depend on leg order.
        private float ReachableHipsOffset(Vector3 up, float planned, float deltaTime, out float minimumDrop)
        {
            minimumDrop = 0f;
            float drop = 0f;
            // Without Hips the legs stay where they are, so the heels must lift further to reach the ground.
            float applied = hips != null ? planned : 0f;
            foreach (Leg leg in legs)
            {
                bool planted = leg.IsSolved && leg.HasSupport && leg.ContactWeight > 0f;
                Vector3 goal = leg.PlannedAnkle(up);
                UpdateHeelLift(leg, goal, up, planted, applied, deltaTime);
                if (planted)
                {
                    float hold = leg.ContactWeight * (1f - leg.EffectiveRelease);
                    float required = DropToReach(leg, goal, up, planned) * hold;
                    drop = Mathf.Max(drop, required);
                    if (_hasMotionHeight)
                    {
                        float firm = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.5f, 1f, hold));
                        minimumDrop = Mathf.Max(minimumDrop, required * firm);
                    }
                }
            }
            return planned - drop;
        }

        // Calculate the heel lift needed to reach the foot goal, scaled by Contact Weight.
        // Increase the lift immediately, but smooth its return so the foot does not snap flat.
        private void UpdateHeelLift(Leg leg, Vector3 goal, Vector3 up, bool planted, float hipsOffset, float deltaTime)
        {
            float lift = 0f;
            if (planted)
            {
                lift = HeelLiftFor(leg, goal, up, hipsOffset) * leg.ContactWeight;
            }
            float liftTime = hipsSmoothTime * ReachSmoothFraction;
            bool easing = lift < leg.HeelLift && deltaTime > 0f && liftTime > 0f;
            if (easing)
            {
                leg.HeelLift = Mathf.SmoothDamp(leg.HeelLift, lift, ref leg.HeelLiftVelocity, liftTime, Mathf.Infinity, deltaTime);
            }
            else
            {
                leg.HeelLift = lift;
                leg.HeelLiftVelocity = 0f;
            }
        }

        // How far the hips must drop after heel lift for this leg to reach its goal.
        private float DropToReach(Leg leg, Vector3 goal, Vector3 up, float hipsOffset)
        {
            Vector3 lifted = LiftHeel(leg, goal, leg.GoalRotation, leg.HeelLift, out _);
            float highest = HighestReach(leg, lifted, up);
            // Start the drop a little before the leg reaches its limit, so the hips do not jerk. Faster
            // movement starts it earlier. The drop is never smaller than the leg needs, so the foot stays
            // planted.
            float band = Mathf.Min(_reachMargin, 0.06f * leg.Length);
            float excess = hipsOffset - highest;
            if (Mathf.Abs(excess) < band)
            {
                float distance = excess + band;
                return distance * distance / (4f * band);
            }
            return Mathf.Max(excess, 0f);
        }

        // Ease the extra drop for reach in and out quickly, so the body does not jolt when a foot lands
        // lower than the legs can reach.
        private void SmoothReachDrop(float drop, float deltaTime)
        {
            if (deltaTime > 0f)
            {
                _reachDrop = Mathf.SmoothDamp(_reachDrop, drop, ref _reachDropVelocity, hipsSmoothTime * ReachSmoothFraction, Mathf.Infinity, deltaTime);
            }
            else
            {
                _reachDrop = drop;
            }
        }

        // The height of the leg's smoothed ground plane where it passes under Root.
        private float GroundUnderRoot(Leg leg, Vector3 up)
        {
            Vector3 normal = leg.Tilt * up;
            Vector3 toRoot = Vector3.ProjectOnPlane(root.position - leg.ProbeAnkle, up);
            return leg.PlaneHeight - Vector3.Dot(normal, toRoot) / Vector3.Dot(normal, up);
        }
    }
}
