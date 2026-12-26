using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // Compare Root's vertical rise with its horizontal travel to detect climbing.
        // LevelGrade and UphillGrade define the transition from level to uphill, in meters per meter.
        // Smooth both speeds over GradeSmoothTime seconds. Use a minimum travel speed of
        // MinGradeSpeed leg lengths per second to avoid treating tiny movements as steep climbs.
        private const float LevelGrade = 0.03f, UphillGrade = 0.1f;
        private const float GradeSmoothTime = 0.25f;
        private const float MinGradeSpeed = 0.5f;

        // Root's smoothed climb and travel speeds, and how far Root moves uphill, from 0 to 1.
        private float _riseSpeed, _travelSpeed, _uphill;

        // The world ground height under the leading planted feet, followed while climbing.
        private float _leadHeight;
        private bool _hasLeadHeight;

        // Let the hips follow the leading foot when climbing. If no other foot is
        // planted ahead, release the trailing foot so it does not hold the body down.
        private void PlanClimb(ref HipsPlan plan)
        {
            UpdateUphill(plan.Travel, plan.Rise, plan.DeltaTime);
            float climbing = _uphill * uphillLead;

            float leadSum = 0f;
            float leadWeight = 0f;
            foreach (Leg leg in legs)
            {
                leg.Leading = 0f;
                leg.ClimbRelease = 0f;
                bool counts = leg.IsSolved && leg.HasSupport;
                if (counts)
                {
                    leg.Leading = leg.ContactWeight * (1f - leg.Trailing);
                    leadSum += leg.Leading * leg.GroundHeight;
                    leadWeight += leg.Leading;
                }
            }

            // While climbing, bring the hips down toward lower ground more slowly. No foot has to reach down
            // then, and a quick drop would only make the character walk lower.
            plan.DropSmoothing = Mathf.Lerp(plan.DropSmoothing, 1f, climbing);
            if (!plan.HasLegs)
            {
                return;
            }

            float leadShare = Mathf.Clamp01(leadWeight);
            UpdateLeadHeight(plan, leadSum, leadWeight, leadShare);
            float holdLower = ReleaseTrailingFeet(climbing);

            float level = Mathf.Lerp(plan.LevelTarget, _leadHeight - plan.PlaneHeight, climbing * (1f - holdLower));
            float uphillRise = Mathf.Max(0f, plan.SlopeAhead) * climbing;
            float slope = plan.SlopeTarget + uphillRise;
            float target = plan.Combine(level, slope);
            if (climbing > 0f)
            {
                target = Mathf.Lerp(target, CapToPlantedReach(target), climbing);
            }
            plan.Target = target;

            // With a leading foot on the ground, the hips follow its height in the world when Root steps
            // up a ledge, so smoothing only eases them onto each higher step.
            plan.StepHold = climbing * leadShare;
        }

        // How far Root moves uphill, from its climb per meter traveled, smoothed over GradeSmoothTime.
        private void UpdateUphill(Vector3 travel, float rise, float deltaTime)
        {
            if (deltaTime <= 0f)
            {
                return;
            }
            float length = 0f;
            foreach (Leg leg in legs)
            {
                length = Mathf.Max(length, leg.Length);
            }
            float blend = 1f - Mathf.Exp(-deltaTime / GradeSmoothTime);
            _travelSpeed = Mathf.Lerp(_travelSpeed, travel.magnitude / deltaTime, blend);
            _riseSpeed = Mathf.Lerp(_riseSpeed, rise / deltaTime, blend);
            float minSpeed = Mathf.Max(MinGradeSpeed * length, 1e-4f);
            float grade = _riseSpeed / Mathf.Max(_travelSpeed, minSpeed);
            _uphill = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(LevelGrade, UphillGrade, grade));
        }

        // Blend the stored ground height toward the leading feet as they become planted.
        // When no leading foot is planted, move the stored height with Root so the hips
        // keep rising with the body between landings.
        private void UpdateLeadHeight(HipsPlan plan, float leadSum, float leadWeight, float leadShare)
        {
            if (_hasLeadHeight)
            {
                _leadHeight += plan.Rise * (1f - leadShare);
            }
            else
            {
                _leadHeight = plan.PlaneHeight + plan.LowestFoot;
                _hasLeadHeight = true;
            }
            if (leadWeight > 1e-4f)
            {
                _leadHeight = Mathf.Lerp(_leadHeight, leadSum / leadWeight, leadShare);
            }
        }

        // Release a trailing foot when no other foot is planted ahead of it.
        // Otherwise, let it hold the hips at the lower level. Return the strongest hold.
        private float ReleaseTrailingFeet(float climbing)
        {
            float holdLower = 0f;
            for (int i = 0; i < legs.Count; i++)
            {
                Leg leg = legs[i];
                if (!leg.IsSolved)
                {
                    continue;
                }
                float plantedAhead = 0f;
                for (int j = 0; j < legs.Count; j++)
                {
                    if (j != i)
                    {
                        plantedAhead = Mathf.Max(plantedAhead, legs[j].Leading);
                    }
                }
                float release = leg.Trailing * climbing * (1f - plantedAhead);

                // Once a planted foot starts to leave the ground early, it keeps leaving until it lifts,
                // so a foot landing ahead of it does not pull it and the hips back down.
                bool planted = leg.HasSupport && leg.ContactWeight > 0f;
                if (planted)
                {
                    release = Mathf.Max(release, leg.PlantedRelease);
                    leg.PlantedRelease = release;
                }
                else
                {
                    leg.PlantedRelease = 0f;
                }
                leg.ClimbRelease = release;
                if (leg.HasSupport)
                {
                    holdLower = Mathf.Max(holdLower, leg.ContactWeight * leg.Trailing * plantedAhead);
                }
            }
            return holdLower;
        }

        // Limit how high the hips can move based on the reach of each planted leg.
        // Apply the limit before smoothing so the hips do not overshoot and drop back with each stride.
        private float CapToPlantedReach(float target)
        {
            float cap = target;
            foreach (Leg leg in legs)
            {
                bool planted = leg.IsSolved && leg.HasSupport && leg.ContactWeight > 0f;
                if (!planted)
                {
                    continue;
                }
                float highest = HighestHipsOffset(leg);
                float holding = leg.ContactWeight * (1f - leg.EffectiveRelease);
                if (highest < cap)
                {
                    cap = Mathf.Lerp(cap, highest, holding);
                }
            }
            return cap;
        }

        // Reduce downward ground correction while a trailing foot is swinging.
        // This keeps it from being pulled back toward the lower step. The reduction follows
        // Trailing and Contact Weight. Upward correction still applies.
        private static Vector3 KeepSwingingFootOffLowerGround(Leg leg, Vector3 goal, Vector3 up)
        {
            float swingingBehind = leg.Trailing * (1f - leg.ContactWeight);
            if (swingingBehind > 0f && leg.Offset < 0f)
            {
                goal += up * (-leg.Offset * swingingBehind);
            }
            return goal;
        }

    }
}
