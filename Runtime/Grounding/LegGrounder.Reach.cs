using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // Reduce Max Leg Extension by this fraction of leg length when the foot is fully trailing.
        // This leaves some knee bend during heel lift.
        private const float TrailingKneeBend = 0.04f;

        // The highest hips offset at which a leg reaches its planned ankle goal with its stored heel lift,
        // before the hips move. A trailing leg keeps some knee bend.
        private float HighestHipsOffset(Leg leg)
        {
            Vector3 up = root.up;
            Vector3 goal = LiftHeel(leg, leg.PlannedAnkle(up), leg.GoalRotation, leg.HeelLift, out _);
            return HighestReach(leg, goal, up, TrailingExtension(leg));
        }

        // How far a planted leg stretches before its heel lifts, as a fraction of its length. A trailing
        // foot lifts its heel early enough to keep some knee bend, instead of pushing off with the leg
        // locked straight.
        private float TrailingExtension(Leg leg)
        {
            return maxLegExtension - TrailingKneeBend * leg.Trailing;
        }

        // The highest hips offset at which a leg still reaches an ankle goal, stretched to Max Leg Extension.
        private float HighestReach(Leg leg, Vector3 goal, Vector3 up)
        {
            return HighestReach(leg, goal, up, maxLegExtension);
        }

        // The highest point on the vertical line through the hip that is within reach of the goal. Beyond
        // horizontal reach, the goal's height relative to the hip.
        private static float HighestReach(Leg leg, Vector3 goal, Vector3 up, float extension)
        {
            Vector3 toGoal = goal - leg.Hip.position;
            float vertical = Vector3.Dot(toGoal, up);
            float horizontal = (toGoal - up * vertical).sqrMagnitude;
            float reach = leg.Length * extension;
            return vertical + Mathf.Sqrt(Mathf.Max(0f, reach * reach - horizontal));
        }

        // Raise a goal below the leg's reach straight up to the edge of the reach. Goals beyond horizontal
        // reach stay put.
        private Vector3 WithinReach(Leg leg, Vector3 goal, Vector3 up)
        {
            Vector3 toGoal = goal - leg.Hip.position;
            float vertical = Vector3.Dot(toGoal, up);
            float across = (toGoal - up * vertical).sqrMagnitude;
            float reach = leg.Length * TrailingExtension(leg);
            if (across >= reach * reach)
            {
                return goal;
            }
            float lowestReach = -Mathf.Sqrt(reach * reach - across);
            if (vertical >= lowestReach)
            {
                return goal;
            }
            return goal + up * (lowestReach - vertical);
        }

        // How far toes can still bend up, in degrees: Max Toe Lift less their bend in the animation.
        private float ToeRoom(Leg leg)
        {
            return Mathf.Max(0f, maxToeLift - Mathf.Max(0f, leg.AnimatedToeBend));
        }

        // How far a planted foot may lift its heel, in degrees. With a toe bone, the toes bend back by the
        // heel lift to stay flat, so heel lift shares the toe room. Without one, heel lift plus the sole's
        // animated pitch stays within Max Toe Lift.
        private float HeelLiftRoom(Leg leg, Vector3 up)
        {
            if (HasToeHinge(leg))
            {
                return Mathf.Max(0f, ToeRoom(leg) - leg.ToeLift);
            }
            Vector3 forward = leg.Ankle.rotation * (leg.FootFrame * Vector3.forward);
            float heelUp = -Mathf.Asin(Mathf.Clamp(Vector3.Dot(forward, up), -1f, 1f)) * Mathf.Rad2Deg;
            return Mathf.Max(0f, maxToeLift - Mathf.Max(0f, heelUp));
        }

        // Find the heel lift needed at the proposed hips offset, bounded by toe room and Trailing.
        // Return zero if the leg already reaches, or the allowed lift if it still cannot reach.
        private float HeelLiftFor(Leg leg, Vector3 goal, Vector3 up, float hips)
        {
            float extension = TrailingExtension(leg);
            float unlifted = HighestReach(leg, goal, up, extension);
            if (unlifted >= hips)
            {
                return 0f;
            }
            float limit = HeelLiftRoom(leg, up) * leg.Trailing;
            if (limit <= 0f)
            {
                return 0f;
            }

            // Step the lift up until the leg reaches, then interpolate between the last two steps, so the
            // lift changes smoothly as the foot moves back.
            float previousLift = 0f;
            float previousHighest = unlifted;
            int steps = Mathf.CeilToInt(limit / ToeLiftStep);
            for (int i = 1; i <= steps; i++)
            {
                float angle = Mathf.Min(i * ToeLiftStep, limit);
                Vector3 lifted = LiftHeel(leg, goal, leg.GoalRotation, angle, out _);
                float highest = HighestReach(leg, lifted, up, extension);
                if (highest >= hips)
                {
                    float share = Mathf.InverseLerp(previousHighest, highest, hips);
                    return Mathf.Lerp(previousLift, angle, share);
                }
                previousLift = angle;
                previousHighest = highest;
            }
            return limit;
        }

        // Roll the foot forward about its pivot by 'angle' degrees, lifting the heel. Returns the new ankle
        // position, and its rotation in lifted.
        private static Vector3 LiftHeel(Leg leg, Vector3 position, Quaternion rotation, float angle, out Quaternion lifted)
        {
            if (angle <= 0f)
            {
                lifted = rotation;
                return position;
            }
            Vector3 pivot = position + rotation * HeelPivot(leg);
            Vector3 axis = rotation * (leg.FootFrame * Vector3.right);
            Quaternion turn = Quaternion.AngleAxis(angle, axis);
            lifted = turn * rotation;
            return pivot + turn * (position - pivot);
        }

        // Where a foot pivots when it lifts its heel, in the ankle's space: the toe joint when the foot has
        // a calibrated toe bone ahead of the ankle, otherwise the front of the sole.
        private static Vector3 HeelPivot(Leg leg)
        {
            if (HasToeHinge(leg))
            {
                return leg.ToeHinge;
            }
            return leg.SoleTip;
        }

        // True when the foot has a calibrated toe bone ahead of the ankle.
        private static bool HasToeHinge(Leg leg)
        {
            return leg.toes != null && leg.ToeHingeDistance > 0f && !float.IsInfinity(leg.ToeHingeDistance);
        }
    }
}
