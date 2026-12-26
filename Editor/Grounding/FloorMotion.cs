using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Editor
{
    // How the floor moves relative to a character during a clip, in leg lengths per second. The floor is still
    // in a clip with root motion. It passes below a character that walks in place, and turns below one that
    // turns in place.
    internal readonly struct FloorMotion
    {
        private readonly struct SolePoint
        {
            internal readonly Vector3 Position;
            internal readonly Vector3 Velocity;

            internal SolePoint(Vector3 position, Vector3 velocity)
            {
                Position = position;
                Velocity = velocity;
            }
        }

        // A sole point moves with the floor when their velocities differ by less than this.
        private const float SameSpeed = 0.23f;

        // At the character's starting position.
        private readonly Vector3 _velocity;

        // In radians per second around the up axis.
        private readonly float _turnSpeed;

        private FloorMotion(Vector3 velocity, float turnSpeed)
        {
            _velocity = velocity;
            _turnSpeed = turnSpeed;
        }

        internal Vector3 VelocityAt(Vector3 position)
        {
            return _velocity + Vector3.Cross(Vector3.up * _turnSpeed, position);
        }

        // Every sole near the floor suggests the floor motion on which it would stand still. Standing soles
        // agree on that motion and swinging ones do not, so take the one that fits the most sole points.
        internal static FloorMotion Find(SoleMotion motion, float[] nearFloor)
        {
            var points = new List<SolePoint>();
            var suggestions = new List<FloorMotion>();
            for (int i = 0; i < motion.SampleCount; i++)
            {
                for (int leg = 0; leg < motion.LegCount; leg++)
                {
                    List<SolePoint> sole = FindPointsNearFloor(motion, i, leg, nearFloor[leg]);
                    if (sole.Count > 0)
                    {
                        points.AddRange(sole);
                        suggestions.Add(Fit(sole));
                    }
                }
            }

            var best = new FloorMotion();
            int most = 0;
            var fitting = new List<SolePoint>();
            int step = Mathf.Max(1, suggestions.Count / 300);
            for (int i = 0; i < suggestions.Count; i += step)
            {
                suggestions[i].FindFitting(points, fitting);
                if (fitting.Count > most)
                {
                    most = fitting.Count;
                    best = suggestions[i];
                }
            }
            for (int i = 0; i < 5 && most > 0; i++)
            {
                best.FindFitting(points, fitting);
                if (fitting.Count > 0)
                {
                    best = Fit(fitting);
                }
            }
            return best;
        }

        private static List<SolePoint> FindPointsNearFloor(SoleMotion motion, int sample, int leg, float nearFloor)
        {
            var points = new List<SolePoint>();
            for (int point = 0; point < motion.PointCount; point++)
            {
                Vector3 position = motion.Position(sample, leg, point);
                if (position.y < nearFloor)
                {
                    Vector3 velocity = motion.Velocity(sample, leg, point);
                    position.y = 0f;
                    velocity.y = 0f;
                    points.Add(new SolePoint(position, velocity));
                }
            }
            return points;
        }

        // The floor motion that comes closest to the velocities of all these points.
        private static FloorMotion Fit(List<SolePoint> points)
        {
            Vector3 center = Vector3.zero;
            Vector3 velocity = Vector3.zero;
            foreach (SolePoint point in points)
            {
                center += point.Position / points.Count;
                velocity += point.Velocity / points.Count;
            }

            float turned = 0f;
            float spread = 0f;
            foreach (SolePoint point in points)
            {
                Vector3 arm = point.Position - center;
                turned += Vector3.Cross(arm, point.Velocity - velocity).y;
                spread += arm.sqrMagnitude;
            }
            float turnSpeed = spread > 1e-6f ? turned / spread : 0f;
            return new FloorMotion(velocity - Vector3.Cross(Vector3.up * turnSpeed, center), turnSpeed);
        }

        private void FindFitting(List<SolePoint> points, List<SolePoint> fitting)
        {
            fitting.Clear();
            foreach (SolePoint point in points)
            {
                Vector3 difference = point.Velocity - VelocityAt(point.Position);
                if (difference.sqrMagnitude < SameSpeed * SameSpeed)
                {
                    fitting.Add(point);
                }
            }
        }
    }
}
