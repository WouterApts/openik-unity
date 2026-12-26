using System.Collections.Generic;
using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // Minimum knee distance from the hip-ankle line, as a fraction of leg length,
        // before the animated pose can replace the stored bend direction.
        private const float ClearBend = 0.05f;

        // Knee distance along the stored bend direction, as a fraction of upper-leg length,
        // over which the pole returns to the animated direction.
        private const float BendBlendRange = 0.15f;

        // Near full extension, hold the knee direction relative to Root. Once the leg bends,
        // its swivel offset decays with the SwivelReturnTime time constant, in seconds.
        private const float StraightSwivelStart = 0.97f;
        private const float SwivelReturnTime = 0.12f;

        // Set the leg's Target and pole, solve, then apply through the solver, so constraints, speed limits,
        // and solver Weight all apply. Grounder Weight scales the hips offset, this goal, and the toe bend.
        private void SolveLeg(Leg leg, Vector3 up, float deltaTime)
        {
            // A script can remove the Target during this Step, in an event of another leg's solver.
            if (!leg.IsSolved || leg.solver.Target == null)
            {
                return;
            }
            Quaternion goalRotation;
            Vector3 goal = LiftHeel(leg, leg.PlannedAnkle(up), leg.GoalRotation, leg.HeelLift, out goalRotation);
            goal = KeepSwingingFootOffLowerGround(leg, goal, up);
            // If the ground is too far below the hip, raise the goal as the foot
            // swings or releases so the knee can stay bent.
            float release = Mathf.Max(leg.EffectiveRelease, 1f - leg.ContactWeight);
            if (release > 0f)
            {
                goal = Vector3.Lerp(goal, WithinReach(leg, goal, up), release);
            }
            Quaternion rotation = Quaternion.Slerp(leg.Ankle.rotation, goalRotation, Weight);
            leg.GoalPosition = Vector3.Lerp(leg.AnimatedAnkle, goal, Weight);
            leg.solver.Target.SetPositionAndRotation(leg.GoalPosition, rotation);

            Vector3 toAnkle = leg.Ankle.position - leg.Hip.position;
            Vector3 toGoal = leg.GoalPosition - leg.Hip.position;
            Quaternion swing = Quaternion.identity;
            if (toAnkle.sqrMagnitude > 1e-8f && toGoal.sqrMagnitude > 1e-8f)
            {
                swing = Quaternion.FromToRotation(toAnkle, toGoal);
            }
            if (leg.animateKneePole && leg.solver as TwoBoneIKSolver != null)
            {
                UpdateKneePole(leg, toGoal, swing, deltaTime);
            }
            if (!leg.solver.SolveWithEndRotation(swing, rotation))
            {
                // The solver's setup is no longer valid. Check the whole setup again in the next Step.
                _initialized = false;
                return;
            }
            leg.solver.Apply(deltaTime);
            // Combine the toe bend needed for higher ground with the bend that keeps the toes flat during heel lift.
            // Clamp the total to the remaining toe range, which may have decreased while the corrections were smoothing.
            float toeBend = Mathf.Min(leg.ToeLift + leg.HeelLift, ToeRoom(leg));
            if (leg.toes != null && toeBend > 0.01f)
            {
                Vector3 axis = leg.Ankle.rotation * (leg.FootFrame * Vector3.right);
                leg.toes.rotation = Quaternion.AngleAxis(-toeBend * Weight * leg.solver.Weight, axis) * leg.toes.rotation;
            }
        }

        // Point the knee pole where the animated knee points, after swinging the leg toward the goal. Near a
        // straight knee, use the last clear bend direction instead. Only poles on this knee move.
        private void UpdateKneePole(Leg leg, Vector3 toGoal, Quaternion swing, float deltaTime)
        {
            if (toGoal.sqrMagnitude < 1e-8f)
            {
                return;
            }
            Vector3 knee = swing * (leg.Knee.position - leg.Hip.position);
            Vector3 ankle = swing * (leg.Ankle.position - leg.Hip.position);
            Quaternion hipRotation = swing * leg.Hip.rotation;
            Vector3 bend = Vector3.ProjectOnPlane(knee, ankle);
            if (bend.sqrMagnitude > ClearBend * ClearBend * leg.Length * leg.Length)
            {
                leg.BendLocal = Quaternion.Inverse(hipRotation) * bend.normalized;
            }

            Vector3 axis = toGoal.normalized;
            Vector3 current = Vector3.ProjectOnPlane(knee, axis);
            Vector3 stored = Vector3.ProjectOnPlane(hipRotation * leg.BendLocal, axis);
            Vector3 direction = current.normalized;
            if (stored.sqrMagnitude > 1e-8f)
            {
                stored.Normalize();
                float upperLength = Vector3.Distance(leg.Hip.position, leg.Knee.position);
                float offset = Vector3.Dot(current, stored) / upperLength;
                float blend = Mathf.SmoothStep(0f, 1f, offset / BendBlendRange);
                direction = blend > 0f ? Vector3.Lerp(stored, current.normalized, blend).normalized : stored;
            }
            if (direction.sqrMagnitude < 1e-10f)
            {
                return;
            }
            direction = HoldStraightSwivel(leg, direction, axis, toGoal.magnitude, deltaTime);
            IReadOnlyList<IKPole> poles = leg.solver.Poles;
            for (int i = 0; i < poles.Count; i++)
            {
                IKPole pole = poles[i];
                if (pole.BendJoint == leg.Knee && pole.Target != null)
                {
                    pole.Target.position = leg.Hip.position + direction * leg.Length;
                }
            }
        }

        // Near full extension, keep the previous bend direction relative to Root, because moving the pole
        // would mainly twist the straight leg. The offset fades out as the knee bends again.
        private Vector3 HoldStraightSwivel(Leg leg, Vector3 direction, Vector3 axis, float distance, float deltaTime)
        {
            float reach = leg.Length * maxLegExtension;
            float straightness = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(StraightSwivelStart * reach, reach, distance));

            float held = leg.SwivelOffset;
            if (deltaTime > 0f)
            {
                held *= Mathf.Exp(-deltaTime / SwivelReturnTime);
            }
            Vector3 previous = Vector3.ProjectOnPlane(root.rotation * leg.PreviousBend, axis);
            bool hasPrevious = leg.HasPreviousBend && previous.sqrMagnitude > 1e-8f;
            if (hasPrevious && straightness > 0f)
            {
                float keepPrevious = Vector3.SignedAngle(direction, previous, axis);
                held = Mathf.Lerp(held, keepPrevious, straightness);
            }
            leg.SwivelOffset = held;

            Vector3 result = Quaternion.AngleAxis(held, axis) * direction;
            leg.PreviousBend = Quaternion.Inverse(root.rotation) * result;
            leg.HasPreviousBend = true;
            return result;
        }
    }
}
