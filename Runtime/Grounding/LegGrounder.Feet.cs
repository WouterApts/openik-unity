using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // Height tolerance, in meters at unit foot scale, for telling a slope from a step edge.
        private const float StepTolerance = 0.01f;

        // Hits steeper than this, in degrees, are walls or step risers. Feet never tilt to match them.
        private const float SupportAngle = 70f;

        // Below this fraction of Swing Speed, foot speed adds no anticipation.
        private const float PlantedSpeedFraction = 1f / 3f;

        // With script or curve contact, a foot keeps its animated height above the floor until Contact
        // Weight passes this value. It then settles onto the ground.
        private const float ClearanceFadeStart = 0.9f;

        // The increment, in degrees, in which toes bend up onto higher ground.
        private const float ToeLiftStep = 2.5f;

        // The sole grid: points along the foot, and across it when the leg's width is above zero.
        internal const int SoleLengthSamples = 5;
        private const int SoleWidthSamples = 3;

        // Ground height under each sole point from the last ProbeSole call, or negative infinity without a hit.
        private readonly float[] _soleGround = new float[SoleLengthSamples * SoleWidthSamples];

        // Plan one foot from its animated pose: contact, tilt, and how far the ankle moves. Moves nothing.
        private void PlanFoot(Leg leg, Vector3 up, float deltaTime)
        {
            Vector3 ankle = leg.Ankle.position;
            leg.AnimatedAnkle = ankle;
            Quaternion animatedRotation = leg.Ankle.rotation;
            Quaternion animatedFrame = animatedRotation * leg.FootFrame;
            float planeHeight = Vector3.Dot(root.position, up);

            // Contact comes from ContactOverride, then the contact curve, then the sole's height above the Root plane.
            float clearance = Vector3.Dot(ankle, up) + LowestSolePoint(leg, animatedRotation, up) - planeHeight;
            float plantedHeight = plantedClearance * leg.Length;
            float swingHeight = swingClearance * leg.Length;
            float nearGround = 1f - Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(plantedHeight, swingHeight, clearance));
            float contact = leg.ContactOverride >= 0f ? leg.ContactOverride : leg.CurveContact;
            bool hasExplicitContact = contact >= 0f;
            float contactWeight = hasExplicitContact ? Mathf.Clamp01(contact) : nearGround;
            leg.ContactWeight = contactWeight;

            Vector3 velocity = Vector3.zero;
            if (leg.HasPreviousAnkle && deltaTime > 0f)
            {
                velocity = Vector3.ProjectOnPlane(ankle - leg.PreviousAnkle, up) / deltaTime;
            }
            bool hadPrevious = leg.HasPreviousAnkle;
            Vector3 previousProbe = leg.ProbeAnkle;
            leg.PreviousAnkle = ankle;
            leg.HasPreviousAnkle = true;

            bool canLock = footLockStrength > 0f && leg.IsSolved;
            if (!canLock)
            {
                leg.Lock = default;
            }
            Vector3 centreAnkle = ankle + leg.Lock.Correction * footLockStrength;
            bool hasCentreGround = Probe(centreAnkle, planeHeight, up, out RaycastHit centre);
            Vector3 heading = Vector3.ProjectOnPlane(animatedFrame * Vector3.forward, up);
            Vector3 normal = PlanGroundNormal(leg, centreAnkle, heading, hasCentreGround, centre, planeHeight, up);
            normal = Vector3.RotateTowards(up, normal, maxFootAngle * Mathf.Deg2Rad, 0f);
            leg.GroundNormal = normal;

            // Swinging feet also tilt toward the surface before landing.
            Quaternion tilt = Quaternion.FromToRotation(up, normal);
            leg.Tilt = deltaTime > 0f && footSmoothTime > 0f
                ? Quaternion.Slerp(leg.Tilt, tilt, 1f - Mathf.Exp(-deltaTime / footSmoothTime))
                : tilt;
            Quaternion rotation = leg.Tilt * animatedRotation;

            Vector3 probeVelocity = velocity;
            if (canLock)
            {
                UpdateFootLock(leg, rotation, up, hasExplicitContact, deltaTime);
                ankle += leg.Lock.Correction * footLockStrength;
                if (hadPrevious && deltaTime > 0f)
                {
                    probeVelocity = Vector3.ProjectOnPlane(ankle - previousProbe, up) / deltaTime;
                }
            }
            leg.ProbeAnkle = ankle;

            // The ankle height that rests the sole on the ground. Without ground, rest it on the Root plane.
            float lowestSole = LowestSolePoint(leg, rotation, up);
            SoleSupport sole = ProbeSole(leg, ankle, rotation, planeHeight, up);
            if (canLock)
            {
                CheckFootSupport(leg, sole, deltaTime);
            }
            leg.HasSupport = sole.HasGround;
            leg.SupportPoint = sole.HasGround ? sole.Hit.point : Vector3.zero;
            float restingHeight = planeHeight - lowestSole;
            if (sole.HasGround)
            {
                restingHeight = sole.AnkleHeight(contactWeight);
            }
            float toeLift = sole.ToeLift * contactWeight;
            leg.ToeLift = deltaTime > 0f && footSmoothTime > 0f
                ? Mathf.Lerp(leg.ToeLift, toeLift, 1f - Mathf.Exp(-deltaTime / footSmoothTime))
                : toeLift;

            // Raise the foot early for ground ahead that rises above the current slope.
            float anticipation = Anticipation(leg, contactWeight, velocity);
            if (anticipation > 0f && lookAheadTime > 0f && velocity.sqrMagnitude > 1e-4f)
            {
                Vector3 step = velocity * lookAheadTime;
                SoleSupport aheadSole = ProbeSole(leg, ankle + step, rotation, planeHeight, up);
                if (aheadSole.HasGround)
                {
                    float aheadHeight = aheadSole.AnkleHeight(contactWeight);
                    // Subtract the rise the current slope gives over the step, so a slope alone adds no lift.
                    aheadHeight += Vector3.Dot(normal, step) / Vector3.Dot(normal, up);
                    if (aheadHeight > restingHeight)
                    {
                        restingHeight = Mathf.Lerp(restingHeight, aheadHeight, anticipation);
                    }
                }
            }

            if (canLock && (ankle - centreAnkle).sqrMagnitude > 1e-10f)
            {
                hasCentreGround = Probe(ankle, planeHeight, up, out centre);
            }
            Vector3 underAnkle = hasCentreGround ? centre.point : ankle + up * (planeHeight - Vector3.Dot(ankle, up));
            float smoothedHeight = SmoothAnkleHeight(leg, rotation, underAnkle, restingHeight, probeVelocity, up, deltaTime);

            // The ground under the lowest sole point. Foot roll on level ground does not change it.
            leg.GroundHeight = smoothedHeight + lowestSole;
            leg.Terrain = leg.GroundHeight - planeHeight;

            // Keep the animated height above the floor, so the foot follows its animated arc over the terrain.
            float lift = KeptClearance(clearance, hasExplicitContact, contactWeight, plantedHeight);
            float offset = smoothedHeight + lift - Vector3.Dot(ankle, up);
            leg.Offset = Mathf.Clamp(offset, -maxStepHeight, maxStepHeight);
            leg.GoalRotation = rotation;
        }

        internal struct FootLock
        {
            internal Transform Support;
            internal Vector3 LocalPivot;
            internal Vector3 PreviousPivot;
            internal bool HasPivot;
            internal bool CanPlant;
            internal Vector3 Correction;
            internal Vector3 ReleaseFrom;
            internal float ReleaseElapsed;

            internal void Release()
            {
                Support = null;
                ReleaseFrom = Correction;
                ReleaseElapsed = 0f;
            }
        }

        // Hold the point heel lift rotates around. The ground probes still set height and tilt.
        private void UpdateFootLock(Leg leg, Quaternion rotation, Vector3 up, bool explicitContact, float deltaTime)
        {
            ref FootLock state = ref leg.Lock;
            if (deltaTime <= 0f)
            {
                return;
            }

            Vector3 pivot = leg.AnimatedAnkle + rotation * HeelPivot(leg);
            // A climbing release can still be fading when the foot lands in front again. It only unlocks the
            // foot while the foot trails.
            float contact = leg.ContactWeight * (1f - leg.Release);
            bool leaving = leg.ClimbRelease * leg.Trailing > 0.65f;
            float speed = 0f;
            if (state.HasPivot && !explicitContact)
            {
                // A low swing can look planted when contact comes from sole height alone.
                Vector3 travel = Vector3.ProjectOnPlane(pivot - state.PreviousPivot, up);
                speed = travel.magnitude / (leg.Length * deltaTime);
            }
            state.PreviousPivot = pivot;
            state.HasPivot = true;
            state.CanPlant = !leaving && contact >= 0.95f && speed < 0.7f;

            if (state.Support == null && !ReferenceEquals(state.Support, null))
            {
                state.Release();
            }
            if (state.Support != null)
            {
                Vector3 anchor = state.Support.TransformPoint(state.LocalPivot);
                Vector3 drift = Vector3.ProjectOnPlane(anchor - pivot, up);
                if (drift.sqrMagnitude >= leg.Length * leg.Length)
                {
                    state = default;
                    return;
                }
                if (!explicitContact)
                {
                    // A foot that moves along with its support is not swinging.
                    float relativeSpeed = (drift - state.Correction).magnitude / (leg.Length * deltaTime);
                    speed = Mathf.Min(speed, relativeSpeed);
                }
                if (!leaving && contact >= 0.65f && speed < 1.4f)
                {
                    // Let the anchor slide once it is more than a tenth of the leg length away from the
                    // animated foot.
                    state.Correction = Vector3.ClampMagnitude(drift, leg.Length * 0.1f);
                    if (state.Correction.sqrMagnitude < drift.sqrMagnitude)
                    {
                        state.LocalPivot = state.Support.InverseTransformPoint(pivot + state.Correction);
                    }
                    return;
                }
                state.Release();
            }

            // Ease out the last correction. Chasing the old anchor would pull the swinging foot back.
            state.ReleaseElapsed += deltaTime;
            if (state.ReleaseElapsed >= footLockReleaseTime)
            {
                state.Correction = Vector3.zero;
                return;
            }
            float remaining = Mathf.SmoothStep(1f, 0f, state.ReleaseElapsed / footLockReleaseTime);
            state.Correction = state.ReleaseFrom * remaining;
        }

        private static void CheckFootSupport(Leg leg, SoleSupport sole, float deltaTime)
        {
            if (deltaTime <= 0f)
            {
                return;
            }
            ref FootLock state = ref leg.Lock;
            Transform support = sole.HasGround ? sole.Hit.transform : null;
            if (state.Support != null && state.Support != support)
            {
                state.Release();
                return;
            }
            if (support != null && state.Support == null && state.CanPlant)
            {
                state.Support = support;
                state.LocalPivot = support.InverseTransformPoint(state.PreviousPivot + state.Correction);
            }
        }

        // How far a foot looks ahead for higher ground, from 0 to 1. Swinging feet look ahead, and so do fast
        // feet that are still low. This does not change Contact Weight.
        private float Anticipation(Leg leg, float contactWeight, Vector3 velocity)
        {
            float fromContact = 1f - contactWeight;
            if (swingSpeed <= 0f)
            {
                return fromContact;
            }
            float speed = velocity.magnitude / (swingSpeed * leg.Length);
            float fromSpeed = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(PlantedSpeedFraction, 1f, speed));
            return Mathf.Max(fromContact, fromSpeed);
        }

        // The ground normal the foot tilts to. On one surface, such as a slope, the heel-to-toe line sets the
        // pitch. Across a step edge, the foot takes the surface under the ankle instead of tipping over.
        private Vector3 PlanGroundNormal(Leg leg, Vector3 ankle, Vector3 heading, bool hasCentre, RaycastHit centre, float planeHeight, Vector3 up)
        {
            bool centreSupports = hasCentre && Supports(centre.normal, up);
            bool hasHeel = false;
            bool hasToe = false;
            RaycastHit heel = default;
            RaycastHit toe = default;
            if (heading.sqrMagnitude > 1e-6f)
            {
                Vector3 forward = heading.normalized;
                Vector3 heelPosition = ankle - forward * (leg.heelLength * leg.FootScale);
                Vector3 toePosition = ankle + forward * (leg.toeLength * leg.FootScale);
                hasHeel = Probe(heelPosition, planeHeight, up, out heel) && Supports(heel.normal, up);
                hasToe = Probe(toePosition, planeHeight, up, out toe) && Supports(toe.normal, up);
            }

            if (hasHeel && hasToe)
            {
                bool oneSurface = OnOneSurface(heel, toe, up, StepTolerance * leg.FootScale);
                if (oneSurface)
                {
                    Vector3 side = Vector3.ProjectOnPlane(Vector3.Cross(up, heading), heel.normal + toe.normal);
                    Vector3 pitched = Vector3.Cross(toe.point - heel.point, side);
                    if (pitched.sqrMagnitude > 1e-8f)
                    {
                        return pitched.normalized;
                    }
                }
                RaycastHit underAnkle = SurfaceUnderAnkle(heel, toe, hasCentre, centre, up);
                return underAnkle.normal;
            }
            if (centreSupports)
            {
                return centre.normal;
            }
            if (hasHeel)
            {
                return heel.normal;
            }
            if (hasToe)
            {
                return toe.normal;
            }
            return up;
        }

        // True when a hit is flat enough for the foot to tilt to.
        private static bool Supports(Vector3 normal, Vector3 up)
        {
            return Vector3.Angle(normal, up) <= SupportAngle;
        }

        // True when the heel and toe hits lie on one smooth surface. There, the heel-to-toe line climbs at a
        // rate between the slopes at its two ends. Across a step edge it climbs much faster.
        private static bool OnOneSurface(RaycastHit heel, RaycastHit toe, Vector3 up, float tolerance)
        {
            Vector3 chord = toe.point - heel.point;
            Vector3 run = Vector3.ProjectOnPlane(chord, up);
            float rise = Vector3.Dot(chord, up);
            float heelRise = SurfaceRise(heel.normal, run, up);
            float toeRise = SurfaceRise(toe.normal, run, up);
            float lowest = Mathf.Min(heelRise, toeRise) - tolerance;
            float highest = Mathf.Max(heelRise, toeRise) + tolerance;
            return rise >= lowest && rise <= highest;
        }

        // How far a surface with this normal climbs along a horizontal run.
        private static float SurfaceRise(Vector3 normal, Vector3 run, Vector3 up)
        {
            return -Vector3.Dot(normal, run) / Vector3.Dot(normal, up);
        }

        // Choose the heel or toe surface whose plane passes closest to the hit under the ankle.
        // This prevents a small bump under the ankle from setting the foot's tilt.
        // If the ankle probe missed, use the higher hit.
        private static RaycastHit SurfaceUnderAnkle(RaycastHit heel, RaycastHit toe, bool hasCentre, RaycastHit centre, Vector3 up)
        {
            if (hasCentre)
            {
                float heelDistance = Mathf.Abs(Vector3.Dot(centre.point - heel.point, heel.normal));
                float toeDistance = Mathf.Abs(Vector3.Dot(centre.point - toe.point, toe.normal));
                if (heelDistance <= toeDistance)
                {
                    return heel;
                }
                return toe;
            }
            bool heelIsHigher = Vector3.Dot(heel.point - toe.point, up) >= 0f;
            if (heelIsHigher)
            {
                return heel;
            }
            return toe;
        }

        // Smooth the ground height and the extra ankle height needed to clear uneven ground separately.
        // Then fit the current sole to the smoothed plane, so animated foot roll responds immediately.
        // Initialize both values on the first call. After that, zero delta time keeps their stored values.
        private float SmoothAnkleHeight(Leg leg, Quaternion rotation, Vector3 underAnkle, float restingHeight, Vector3 velocity, Vector3 up, float deltaTime)
        {
            Vector3 normal = leg.Tilt * up;
            float height = Vector3.Dot(underAnkle, up);
            float residual = restingHeight - AnkleHeightOnPlane(leg, rotation, height, normal, up);
            if (!leg.HasGroundHeight || deltaTime <= 0f)
            {
                if (!leg.HasGroundHeight)
                {
                    leg.PlaneHeight = height;
                    leg.Residual = residual;
                    leg.PlaneHeightVelocity = 0f;
                    leg.ResidualVelocity = 0f;
                }
                leg.HasGroundHeight = true;
            }
            else
            {
                // Move the plane along the slope by the foot's travel first, so a steady slope does not lag.
                leg.PlaneHeight -= Vector3.Dot(normal, velocity * deltaTime) / Vector3.Dot(normal, up);

                // Smooth both values the same way. When the ankle probe crosses a step edge, their targets
                // jump by equal and opposite amounts, so equal smoothing keeps the sum steady.
                leg.PlaneHeight = SmoothTowards(leg.PlaneHeight, height, ref leg.PlaneHeightVelocity, footSmoothTime, deltaTime);
                leg.Residual = SmoothTowards(leg.Residual, residual, ref leg.ResidualVelocity, footSmoothTime, deltaTime);
            }
            return AnkleHeightOnPlane(leg, rotation, leg.PlaneHeight, normal, up) + leg.Residual;
        }

        // The lowest ankle height that keeps every sole point on or above a plane through the point at
        // heightUnderAnkle under the ankle. The normal must have a nonzero up component.
        private static float AnkleHeightOnPlane(Leg leg, Quaternion rotation, float heightUnderAnkle, Vector3 normal, Vector3 up)
        {
            float normalUp = Vector3.Dot(normal, up);
            float support = float.NegativeInfinity;
            foreach (Vector3 point in leg.Sole)
            {
                Vector3 sole = rotation * point;
                float along = Vector3.Dot(sole, up);
                float plane = heightUnderAnkle - Vector3.Dot(normal, sole - up * along) / normalUp;
                support = Mathf.Max(support, plane - along);
            }
            return support;
        }

        // Ease a height toward its target, no faster than Max Support Speed.
        private float SmoothTowards(float current, float target, ref float velocity, float smoothTime, float deltaTime)
        {
            float height = smoothTime > 0f
                ? Mathf.SmoothDamp(current, target, ref velocity, smoothTime, Mathf.Infinity, deltaTime)
                : target;
            velocity = Mathf.Clamp(velocity, -maxSupportSpeed, maxSupportSpeed);
            return Mathf.MoveTowards(current, height, maxSupportSpeed * deltaTime);
        }

        // How much of the animated sole clearance the goal keeps. Negative clearance is never kept.
        // With contact from a script or curve, the goal keeps all of it until the foot is almost planted.
        // Contact from sole height already depends on the clearance, so only small clearances shrink.
        private static float KeptClearance(float clearance, bool hasExplicitContact, float contactWeight, float plantedHeight)
        {
            if (hasExplicitContact)
            {
                float settled = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(ClearanceFadeStart, 1f, contactWeight));
                return Mathf.Max(clearance, 0f) * (1f - settled);
            }
            return SettleSmallClearance(clearance, plantedHeight);
        }

        // Reduce small positive clearances with a smoothstep factor, so a sole close to the floor settles
        // onto the ground. At twice the planted height and above, keep the full clearance.
        private static float SettleSmallClearance(float clearance, float plantedHeight)
        {
            float band = 2f * plantedHeight;
            if (clearance <= 0f || band <= 0f)
            {
                return Mathf.Max(clearance, 0f);
            }
            if (clearance >= band)
            {
                return clearance;
            }

            float t = clearance / band;
            return clearance * t * t * (3f - 2f * t);
        }

        // Rebuild this frame's sole from the incoming pose: the foot frame, toe hinge, animated toe bend, and
        // sole points, in world meters. Points ahead of the toe hinge bend with the animated toes.
        internal static void UpdateSoleGeometry(Leg leg)
        {
            int columns = leg.width > 0f ? SoleWidthSamples : 1;
            int count = SoleLengthSamples * columns;
            if (leg.Sole.Length != count)
            {
                leg.Sole = new Vector3[count];
                leg.SoleLongitudes = new float[count];
            }
            leg.FootFrame = Quaternion.Euler(leg.footRotation);
            Quaternion inverseAnkle = Quaternion.Inverse(leg.Ankle.rotation);
            // Scales ankle-local units to world meters, without the ankle's rotation.
            Matrix4x4 toMeters = Matrix4x4.Rotate(inverseAnkle) * leg.Ankle.localToWorldMatrix;
            leg.FootScale = toMeters.MultiplyVector(leg.FootFrame * Vector3.forward).magnitude;
            leg.ToeHinge = toMeters.MultiplyVector(leg.CalibratedToeHinge);
            // Without a toe bone, no sole point counts as ahead of the hinge.
            leg.ToeHingeDistance = float.PositiveInfinity;
            leg.AnimatedToeBend = 0f;
            Quaternion bend = Quaternion.identity;
            if (leg.toes != null)
            {
                float alongFoot = (Quaternion.Inverse(leg.FootFrame) * leg.CalibratedToeHinge).z;
                leg.ToeHingeDistance = alongFoot * leg.FootScale;
                bend = inverseAnkle * leg.toes.rotation * Quaternion.Inverse(leg.ToeRest);
                // The bend about the foot's sideways axis, positive with the toes up.
                Vector3 side = leg.FootFrame * Vector3.right;
                Vector3 forward = leg.FootFrame * Vector3.forward;
                Vector3 bent = Vector3.ProjectOnPlane(bend * forward, side);
                leg.AnimatedToeBend = -Vector3.SignedAngle(forward, bent, side);
            }
            for (int row = 0; row < SoleLengthSamples; row++)
            {
                float longitude = Mathf.Lerp(-leg.heelLength, leg.toeLength, row / (SoleLengthSamples - 1f));
                for (int column = 0; column < columns; column++)
                {
                    float sideways = 0f;
                    if (columns > 1)
                    {
                        sideways = (column - 1) * leg.width * 0.5f;
                    }
                    int i = row * columns + column;
                    Vector3 local = leg.FootFrame * new Vector3(sideways, -leg.ankleHeight, longitude);
                    Vector3 point = toMeters.MultiplyVector(local);
                    float distance = longitude * leg.FootScale;
                    leg.SoleLongitudes[i] = distance;
                    if (distance > leg.ToeHingeDistance)
                    {
                        point = leg.ToeHinge + bend * (point - leg.ToeHinge);
                    }
                    leg.Sole[i] = point;
                }
            }
            Vector3 tip = leg.FootFrame * new Vector3(0f, -leg.ankleHeight, leg.toeLength);
            leg.SoleTip = toMeters.MultiplyVector(tip);
        }

        // The height of the lowest sole point relative to the ankle, for this ankle rotation. Usually negative.
        private static float LowestSolePoint(Leg leg, Quaternion rotation, Vector3 up)
        {
            float lowest = float.PositiveInfinity;
            foreach (Vector3 point in leg.Sole)
            {
                lowest = Mathf.Min(lowest, Vector3.Dot(rotation * point, up));
            }
            return lowest;
        }

        // How a sole rests on the ground at one ankle position. Heights are ankle heights along up.
        private struct SoleSupport
        {
            // True when at least one sole probe hit ground.
            public bool HasGround;

            // The ankle height that keeps every sole point on or above the ground.
            public float Height;

            // The ankle height that keeps the points behind the toe hinge on or above the ground.
            public float BodyHeight;

            // Extra toe bend, in degrees, that lets the ankle stay at BodyHeight. Zero when the toes do not bend.
            public float ToeLift;

            // The hit that sets Height.
            public RaycastHit Hit;

            // A planted foot bends its toes and keeps the body down. A swinging foot lifts as a whole, so
            // its toes do not catch on a step.
            public float AnkleHeight(float contactWeight)
            {
                if (ToeLift <= 0f)
                {
                    return Height;
                }
                return Mathf.Lerp(Height, BodyHeight, contactWeight);
            }
        }

        // Probe the ground under every sole point and find the ankle heights that rest the sole on it.
        // Stores each point's ground height in _soleGround for FindToeLift.
        private SoleSupport ProbeSole(Leg leg, Vector3 ankle, Quaternion rotation, float planeHeight, Vector3 up)
        {
            var support = new SoleSupport
            {
                Height = float.NegativeInfinity,
                BodyHeight = float.NegativeInfinity
            };
            float toeHeight = float.NegativeInfinity;

            // How far each group's highest hit rises above the plane of the first hit. On a continuous slope
            // this is zero, and ankle tilt alone fits the foot.
            float bodyRise = float.NegativeInfinity;
            float toeRise = float.NegativeInfinity;
            Vector3 planePoint = default;
            Vector3 planeNormal = up;

            for (int i = 0; i < leg.Sole.Length; i++)
            {
                Vector3 offset = rotation * leg.Sole[i];
                if (!Probe(ankle + offset, planeHeight, up, out RaycastHit hit))
                {
                    _soleGround[i] = float.NegativeInfinity;
                    continue;
                }
                if (!support.HasGround)
                {
                    planePoint = hit.point;
                    planeNormal = hit.normal;
                    support.HasGround = true;
                }

                float groundHeight = Vector3.Dot(hit.point, up);
                _soleGround[i] = groundHeight;

                // The ankle height that puts this sole point on the ground.
                float neededHeight = groundHeight - Vector3.Dot(offset, up);
                if (neededHeight > support.Height)
                {
                    support.Height = neededHeight;
                    support.Hit = hit;
                }

                float rise = HeightAbovePlane(hit.point, planePoint, planeNormal, up);
                if (IsToePoint(leg, i))
                {
                    toeHeight = Mathf.Max(toeHeight, neededHeight);
                    toeRise = Mathf.Max(toeRise, rise);
                }
                else
                {
                    support.BodyHeight = Mathf.Max(support.BodyHeight, neededHeight);
                    bodyRise = Mathf.Max(bodyRise, rise);
                }
            }

            // Bend the toes only when they need a higher ankle than the body and stand on raised ground.
            bool hasBodyGround = !float.IsNegativeInfinity(support.BodyHeight);
            bool toesNeedMore = toeHeight > support.BodyHeight;
            bool toesOnRaisedGround = toeRise > bodyRise + StepTolerance;
            if (hasBodyGround && toesNeedMore && toesOnRaisedGround)
            {
                support.ToeLift = FindToeLift(leg, rotation, support.BodyHeight, up);
            }
            return support;
        }

        // The smallest extra toe bend, in ToeLiftStep increments within the toe room, that keeps every toe
        // point above its ground while the ankle stays at bodyHeight. Zero when no bend is enough.
        private float FindToeLift(Leg leg, Quaternion rotation, float bodyHeight, Vector3 up)
        {
            float room = ToeRoom(leg);
            Quaternion frame = rotation * leg.FootFrame;
            Vector3 side = frame * Vector3.right;
            Vector3 hinge = rotation * leg.ToeHinge;
            int steps = Mathf.CeilToInt(room / ToeLiftStep);
            for (int step = 1; step <= steps; step++)
            {
                float lift = Mathf.Min(step * ToeLiftStep, room);
                Quaternion bend = Quaternion.AngleAxis(-lift, side);
                if (ToesClear(leg, rotation, hinge, bend, bodyHeight, up))
                {
                    return lift;
                }
            }
            return 0f;
        }

        // True when no bent toe point is below the ground ProbeSole measured under it.
        private bool ToesClear(Leg leg, Quaternion rotation, Vector3 hinge, Quaternion bend, float bodyHeight, Vector3 up)
        {
            for (int i = 0; i < leg.Sole.Length; i++)
            {
                bool hasGround = !float.IsNegativeInfinity(_soleGround[i]);
                if (!IsToePoint(leg, i) || !hasGround)
                {
                    continue;
                }
                Vector3 point = hinge + bend * (rotation * leg.Sole[i] - hinge);
                float pointHeight = bodyHeight + Vector3.Dot(point, up);
                if (pointHeight < _soleGround[i] - 1e-4f)
                {
                    return false;
                }
            }
            return true;
        }

        // True when sole point i is ahead of the toe hinge.
        private static bool IsToePoint(Leg leg, int i)
        {
            return leg.SoleLongitudes[i] > leg.ToeHingeDistance;
        }

        // How far a point is above a plane, measured along up.
        private static float HeightAbovePlane(Vector3 point, Vector3 planePoint, Vector3 planeNormal, Vector3 up)
        {
            return Vector3.Dot(point - planePoint, planeNormal) / Mathf.Max(0.001f, Vector3.Dot(planeNormal, up));
        }

        // Cast down through the point, from Max Step Height above the Root plane to Max Step Height below it,
        // whatever the foot's height. Triggers are ignored.
        private bool Probe(Vector3 point, float planeHeight, Vector3 up, out RaycastHit hit)
        {
            Vector3 origin = point + up * (planeHeight + maxStepHeight - Vector3.Dot(point, up));
            return Physics.Raycast(origin, -up, out hit, 2f * maxStepHeight, groundLayers, QueryTriggerInteraction.Ignore);
        }

        // Time constant, in seconds, for smoothing a foot's trailing share.
        private const float TrailingSmoothTime = 0.06f;

        // Ease Trailing toward the planned foot's share. A running hip passes its planted foot in a few
        // frames, so smoothing keeps heel lift, release, and the trailing knee bend from snapping.
        private void UpdateTrailing(Leg leg, Vector3 up, float deltaTime)
        {
            float trailing = 0f;
            if (leg.IsSolved)
            {
                trailing = TrailingShare(leg, leg.PlannedAnkle(up), up);
            }
            float blend = 1f;
            if (deltaTime > 0f)
            {
                blend = 1f - Mathf.Exp(-deltaTime / TrailingSmoothTime);
            }
            leg.Trailing = Mathf.Lerp(leg.Trailing, trailing, blend);
        }

        // How far a foot trails behind its hip along its heading: 0 up to Trailing Start, 1 from Fully
        // Trailing on.
        private float TrailingShare(Leg leg, Vector3 goal, Vector3 up)
        {
            Vector3 heading = Vector3.ProjectOnPlane(leg.GoalRotation * (leg.FootFrame * Vector3.forward), up);
            if (heading.sqrMagnitude < 1e-6f)
            {
                return 0f;
            }
            Vector3 fromHip = Vector3.ProjectOnPlane(goal - leg.Hip.position, up);
            float behind = -Vector3.Dot(fromHip, heading.normalized);
            float start = trailingStart * leg.Length;
            float full = fullyTrailing * leg.Length;
            return Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(start, full, behind));
        }
    }
}
