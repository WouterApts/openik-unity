using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.TestTools.Constraints;
using Is = NUnit.Framework.Is;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    public class AimSolverTests
    {
        [TestCase(1)]
        [TestCase(3)]
        public void OffsetMuzzle_AimsWithoutWritingTransforms(int count)
        {
            using var rig = new Rig(count);
            Vector3 before = rig.Aim.position;
            Assert.That(rig.Solver.Solve(), Is.True);
            Assert.That(rig.Aim.position, Is.EqualTo(before));
            Assert.That(rig.Joints[0].rotation, Is.EqualTo(Quaternion.identity));
            Assert.That(rig.Solver.LastSolution.FinalError, Is.LessThan(0.1f));
            rig.Solver.SnapToSolution();
            Assert.That(Vector3.Angle(rig.Aim.forward, rig.Target.position - rig.Aim.position), Is.LessThan(0.1f));
            Assert.That(float.IsNaN(rig.Solver.ApplicationStatus.PositionError), Is.True);
            Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
        }

        [TestCase(1)]
        [TestCase(20)]
        public void HalfWeight_IsAppliedOnce(int iterations)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.MaxIterations = iterations;
            rig.Solver.Weight = 0.5f;
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(45f).Within(0.02f));
        }

        [Test]
        public void ZeroWeights_PreservePose()
        {
            using var rig = new Rig(3);
            rig.Solver.Weight = 0f;
            rig.Solver.Step(1f);
            foreach (Transform joint in rig.Joints) Assert.That(Quaternion.Angle(joint.localRotation, Quaternion.identity), Is.LessThan(0.01f));
            rig.Solver.Weight = 1f;
            rig.Solver.Joints[1].weight = 0f;
            rig.Solver.Step(1f);
            Assert.That(Quaternion.Angle(rig.Joints[1].localRotation, Quaternion.identity), Is.LessThan(0.05f));
            Assert.That(rig.Solver.LastSolution.FinalError, Is.LessThan(0.1f));
        }

        [Test]
        public void Pole_TurnsRollEvenWhenAlreadyAimed()
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.forward * 10f;
            rig.Solver.PoleTarget = rig.Pole;
            rig.Pole.position = Vector3.right * 10f;
            rig.Solver.PoleWeight = 0.5f;
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(rig.Aim.up, Vector3.up), Is.EqualTo(45f).Within(0.05f));
            Assert.That(Vector3.Angle(rig.Aim.forward, Vector3.forward), Is.LessThan(0.05f));
        }

        [Test]
        public void Clamp_ReportsResidualAgainstOriginalTarget()
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.MaxAimAngle = 30f;
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(30f).Within(0.05f));
            Assert.That(rig.Solver.LastSolution.FinalError, Is.EqualTo(60f).Within(0.05f));
            Assert.That(rig.Solver.LastSolution.Converged, Is.False);
        }

        [Test]
        public void HingeAndSpeedLimit_AreHonoredIncludingZeroDeltaTime()
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.up;
            hinge.hingeMinAngle = -30f;
            hinge.hingeMaxAngle = 30f;
            hinge.limitSpeed = true;
            hinge.maxAngularSpeed = 10f;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.Step(0f);
            Assert.That(Quaternion.Angle(rig.Joints[0].rotation, Quaternion.identity), Is.LessThan(0.01f));
            rig.Solver.Apply(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(10f).Within(0.05f));
            Assert.That(rig.Solver.ApplicationStatus.AnyJointLimited, Is.True);
            rig.Solver.SnapToSolution();
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(30f).Within(0.05f));
        }

        [Test]
        public void CoincidentAndUnreachableTargets_KeepFiniteRotations()
        {
            using var rig = new Rig(1);
            foreach (Vector3 position in new[] { rig.Aim.position, Vector3.zero, new Vector3(0.001f, 0f, 0f), Vector3.back * 10f })
            {
                rig.Target.position = position;
                rig.Solver.Solve();
                Quaternion q = rig.Solver.LastSolution.WorldRotations[0];
                Assert.That(float.IsNaN(q.x + q.y + q.z + q.w), Is.False);
            }
        }

        [Test]
        public void InvalidHierarchy_IsRejected()
        {
            using var rig = new Rig(2);
            rig.Solver.SetChain(new[] { rig.Joints[1], rig.Joints[0] });
            LogAssert.Expect(LogType.Error, "[OpenIK] Aim IK Solver disabled: Joints must be the Aim Transform or its ancestors, each listed once, from root to tip.");
            Assert.That(rig.Solver.Solve(), Is.False);
        }

        [TestCase(80f)]
        [TestCase(180f)]
        public void RepeatedSteps_DoNotAllocate(float maxAimAngle)
        {
            using var rig = new Rig(3);
            AddBallSocket(rig.Joints[1], 30f);
            rig.Solver.MaxAimAngle = maxAimAngle;
            TestDelegate steps = () =>
            {
                for (int i = 0; i < 100; i++)
                {
                    rig.Solver.Step(1f / 60f);
                }
            };
            steps();
            Assert.That(steps, Is.Not.AllocatingGCMemory());
        }

        [TestCase(0.25f)]
        [TestCase(1f)]
        public void RelativeWeights_KeepTheirProportions(float scale)
        {
            using var rig = new Rig(3);
            foreach (Transform joint in rig.Joints) joint.localPosition = Vector3.zero;
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.Joints[0].weight = 0.5f * scale;
            rig.Solver.Joints[1].weight = 0.25f * scale;
            rig.Solver.Joints[2].weight = 0.25f * scale;
            rig.Solver.Step(1f);
            Assert.That(Quaternion.Angle(Quaternion.identity, rig.Joints[0].localRotation), Is.EqualTo(45f).Within(0.05f));
            Assert.That(Quaternion.Angle(Quaternion.identity, rig.Joints[1].localRotation), Is.EqualTo(22.5f).Within(0.05f));
            Assert.That(Quaternion.Angle(Quaternion.identity, rig.Joints[2].localRotation), Is.EqualTo(22.5f).Within(0.05f));
        }

        [TestCase(0)]
        [TestCase(1)]
        [TestCase(2)]
        public void SingleNonzeroWeight_ReceivesFullCorrection(int selected)
        {
            using var rig = new Rig(3);
            for (int i = 0; i < 3; i++) rig.Solver.Joints[i].weight = i == selected ? 0.1f : 0f;
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.LastSolution.FinalError, Is.LessThan(0.1f));
            for (int i = 0; i < 3; i++)
                if (i != selected) Assert.That(Quaternion.Angle(rig.Joints[i].localRotation, Quaternion.identity), Is.LessThan(0.05f));
        }

        [TestCase(true)]
        [TestCase(false)]
        public void AllZeroWeightsOrIterations_PreservePose(bool zeroWeights)
        {
            using var rig = new Rig(3);
            if (zeroWeights)
                foreach (AimIKSolver.AimJoint joint in rig.Solver.Joints) joint.weight = 0f;
            else rig.Solver.MaxIterations = 0;
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.LastSolution.IterationsUsed, Is.Zero);
            Assert.That(rig.Solver.LastSolution.Converged, Is.False);
            foreach (Transform joint in rig.Joints)
                Assert.That(Quaternion.Angle(joint.localRotation, Quaternion.identity), Is.LessThan(0.05f));
        }

        [TestCase(0f, 1)]
        [TestCase(0.5f, 1)]
        [TestCase(1f, 1)]
        [TestCase(0.5f, 20)]
        public void MultiJointOverallWeight_BlendsLocalRotationsOnce(float weight, int iterations)
        {
            using var rig = new Rig(3);
            foreach (Transform joint in rig.Joints) joint.localPosition = Vector3.zero;
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.Weight = weight;
            rig.Solver.MaxIterations = iterations;
            rig.Solver.Step(1f);
            foreach (Transform joint in rig.Joints)
                Assert.That(Quaternion.Angle(joint.localRotation, Quaternion.identity), Is.EqualTo(30f * weight).Within(0.05f));
            if (weight > 0f)
            {
                Assert.That(rig.Solver.LastSolution.FinalError, Is.LessThan(0.05f));
                Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.EqualTo(90f * (1f - weight)).Within(0.05f));
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void SkippedAncestorsAndAnimatedAttachment_UseCurrentOffsets(bool referencePose)
        {
            using var rig = new Rig(4);
            rig.Solver.SetChain(new[] { rig.Joints[0], rig.Joints[2] });
            rig.Solver.SolveFromReferencePose = referencePose;
            rig.Solver.Solve();
            rig.Aim.localRotation = Quaternion.Euler(15f, 35f, -20f);
            rig.Aim.localPosition = new Vector3(0.2f, 0.1f, -0.3f);
            rig.Solver.AimAxis = Vector3.right * 2f;
            rig.Joints[3].localRotation = Quaternion.Euler(20f, -10f, 15f);
            if (!referencePose)
            {
                rig.Joints[1].localRotation = Quaternion.Euler(35f, 0f, 10f);
                rig.Joints[0].parent.localScale = Vector3.one * 1.8f;
            }
            rig.Joints[0].parent.SetPositionAndRotation(new Vector3(1f, -2f, 3f), Quaternion.Euler(15f, 40f, 10f));
            rig.Target.position = new Vector3(8f, 4f, 12f);
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(rig.Aim.rotation * rig.Solver.AimAxis, rig.Target.position - rig.Aim.position), Is.LessThan(0.1f));
            for (int i = 0; i < rig.Solver.Chain.Count; i++)
                Assert.That(Vector3.Distance(rig.Solver.Chain.Joints[i].Transform.position, rig.Solver.LastSolution.WorldPositions[i]), Is.LessThan(0.001f));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void BlendingFromOutsideLimits_ClampsTheResult(bool ballSocket)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            if (ballSocket)
            {
                var ball = rig.Joints[0].gameObject.AddComponent<BallSocketIKJoint>();
                ball.swingYawHalfAngle = ball.swingPitchHalfAngle = 30f;
            }
            else
            {
                var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
                hinge.hingeAxis = Vector3.up;
                hinge.hingeMinAngle = -30f;
                hinge.hingeMaxAngle = 30f;
            }
            rig.Solver.Solve();
            rig.Joints[0].localRotation = Quaternion.Euler(0f, 90f, 0f);
            rig.Target.position = Vector3.forward * 10f;
            rig.Solver.Weight = 0.1f;
            rig.Solver.Solve();
            Assert.That(Vector3.Angle(Vector3.forward, rig.Solver.LastSolution.WorldRotations[0] * Vector3.forward), Is.LessThanOrEqualTo(30.05f));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void PartialWeight_BlendsAfterConstraintsAndSpeedLimits(bool limited)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.up;
            hinge.hingeMinAngle = -30f;
            hinge.hingeMaxAngle = 30f;
            hinge.limitSpeed = limited;
            hinge.maxAngularSpeed = 10f;
            rig.Solver.Solve();
            rig.Target.position = Vector3.forward * 10f;
            rig.Joints[0].localRotation = Quaternion.Euler(0f, 90f, 0f);
            rig.Solver.Weight = 0.1f;
            rig.Solver.Step(1f);
            float expected = limited ? 89f : 81f;
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(expected).Within(0.05f));
            Assert.That(rig.Solver.ApplicationStatus.ReachedSolution, Is.False);
        }

        // A spine-like ball socket twists around its up axis, so turning toward a target to the side is twist.
        [TestCase(60f)]
        [TestCase(20f)]
        public void BallSocketTwistAcrossAim_TurnsUpToTheTwistLimit(float twistLimit)
        {
            using var rig = new Rig(1);
            var ball = rig.Joints[0].gameObject.AddComponent<BallSocketIKJoint>();
            ball.constraintAxis = Vector3.up;
            ball.swingPitchHalfAngle = ball.swingYawHalfAngle = 10f;
            ball.twistHalfAngle = twistLimit;
            rig.Target.position = Quaternion.Euler(0f, 40f, 0f) * (Vector3.forward * 10f) + Vector3.up * 0.1f;
            rig.Solver.Step(1f);
            float error = Vector3.Angle(rig.Aim.rotation * rig.Solver.AimAxis, rig.Target.position - rig.Aim.position);
            float turn = Vector3.SignedAngle(Vector3.forward, Vector3.ProjectOnPlane(rig.Joints[0].forward, Vector3.up), Vector3.up);
            if (twistLimit >= 40f)
                Assert.That(error, Is.LessThan(0.1f));
            else
            {
                Assert.That(turn, Is.LessThanOrEqualTo(twistLimit + 0.05f));
                Assert.That(turn, Is.GreaterThan(twistLimit - 1f));
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void JointConfiguration_RespectsStaticSetting(bool staticConfiguration)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.up;
            hinge.hingeMinAngle = -30f;
            hinge.hingeMaxAngle = 30f;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.StaticSolverConfiguration = staticConfiguration;
            rig.Solver.Solve();
            hinge.hingeMaxAngle = 60f;
            rig.Solver.Solve();
            Assert.That(Vector3.Angle(Vector3.forward, rig.Solver.LastSolution.WorldRotations[0] * Vector3.forward),
                Is.EqualTo(staticConfiguration ? 30f : 60f).Within(0.05f));
        }

        [TestCase(1)]
        [TestCase(20)]
        public void PartialPoleWeight_DoesNotGrowWithIterations(int iterations)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.forward * 10f;
            rig.Pole.position = Vector3.right * 10f;
            rig.Solver.PoleTarget = rig.Pole;
            rig.Solver.PoleWeight = 0.25f;
            rig.Solver.MaxIterations = iterations;
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(rig.Aim.up, Vector3.up), Is.EqualTo(22.5f).Within(0.05f));
        }

        [Test]
        public void OffsetMuzzleWithPole_RechecksAimAfterRoll()
        {
            using var rig = new Rig(3);
            rig.Solver.PoleTarget = rig.Pole;
            rig.Solver.PoleWeight = 1f;
            rig.Pole.position = new Vector3(-3f, 5f, 1f);
            rig.Solver.MaxIterations = 40;
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
            Vector3 up = Vector3.ProjectOnPlane(rig.Aim.up, rig.Aim.forward);
            Vector3 pole = Vector3.ProjectOnPlane(rig.Pole.position - rig.Aim.position, rig.Aim.forward);
            Assert.That(Vector3.Angle(up, pole), Is.LessThan(0.1f));
        }

        [TestCase(0)]
        [TestCase(1)]
        [TestCase(2)]
        public void DegeneratePoles_DoNotAffectAimedPose(int kind)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.forward * 10f;
            rig.Solver.PoleTarget = rig.Pole;
            rig.Solver.PoleWeight = 1f;
            rig.Pole.position = kind == 0 ? rig.Aim.position : rig.Target.position;
            if (kind == 2) rig.Solver.PoleAxis = Vector3.forward;
            rig.Solver.Step(1f);
            Assert.That(Quaternion.Angle(rig.Joints[0].rotation, Quaternion.identity), Is.LessThan(0.05f));
        }

        [Test]
        public void CoincidentTarget_PreservesPoseWithoutConvergence()
        {
            using var rig = new Rig(3);
            rig.Target.position = rig.Aim.position;
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.LastSolution.Converged, Is.False);
            Assert.That(rig.Solver.LastSolution.FinalError, Is.EqualTo(float.PositiveInfinity));
            foreach (Transform joint in rig.Joints)
                Assert.That(Quaternion.Angle(joint.localRotation, Quaternion.identity), Is.LessThan(0.05f));
        }

        [TestCase(-0.001f)]
        [TestCase(0f)]
        [TestCase(0.001f)]
        public void OppositeTarget_ReachesWithFinitePose(float x)
        {
            using var rig = new Rig(1);
            rig.Target.position = new Vector3(x, 0f, -10f);
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
        }

        [TestCase(0)]
        [TestCase(1)]
        [TestCase(2)]
        [TestCase(3)]
        [TestCase(4)]
        public void InvalidSetup_IsRejected(int kind)
        {
            using var rig = new Rig(2);
            string error = "Joints must be the Aim Transform or its ancestors, each listed once, from root to tip.";
            if (kind == 0) rig.Solver.SetChain(new Transform[] { null });
            if (kind == 1) rig.Solver.SetChain(new[] { rig.Joints[0], rig.Joints[0] });
            if (kind == 2) rig.Solver.SetChain(new[] { rig.Target });
            if (kind == 3) { rig.Solver.AimAxis = Vector3.zero; error = "Aim Axis must be finite and nonzero."; }
            if (kind == 4) { rig.Solver.AimTransform = null; error = "Assign the Aim Transform."; }
            LogAssert.Expect(LogType.Error, "[OpenIK] Aim IK Solver disabled: " + error);
            Assert.That(rig.Solver.Solve(), Is.False);
        }

        [Test]
        public void ComponentAddedByScript_CanBeSetUpAfterAwake()
        {
            using var rig = new Rig(2);
            var solver = rig.Joints[0].gameObject.AddComponent<AimIKSolver>();
            Invoke(solver, "Awake");
            Assert.That(solver.enabled, Is.True);
            solver.AimTransform = rig.Aim;
            solver.SetChain(rig.Joints);
            Assert.That(solver.Solve(), Is.False, "Without a target there is nothing to solve.");
            Assert.That(solver.enabled, Is.True);
            solver.Target = rig.Target;
            solver.Step(1f);
            Assert.That(solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
            LogAssert.NoUnexpectedReceived();
        }

        [Test]
        public void MaxAimAngleAndWeight_HoldWithoutAnimation()
        {
            using var rig = new Rig(3);
            rig.Target.position = Quaternion.Euler(0f, 110f, 0f) * Vector3.forward * 1000f;
            rig.Solver.MaxAimAngle = 60f;
            foreach (float weight in new[] { 1f, 0.5f, 0f })
            {
                rig.Solver.Weight = weight;
                for (int frame = 0; frame < 5; frame++)
                {
                    rig.Solver.Step(1f);
                    Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(60f * weight).Within(0.05f));
                }
            }
        }

        [Test]
        public void MovedJoint_BecomesTheNewPoseBeforeIK()
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.Weight = 0.5f;
            rig.Solver.Step(1f);
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(45f).Within(0.05f));
            rig.Joints[0].localRotation = Quaternion.Euler(0f, 30f, 0f);
            rig.Solver.Step(1f);
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(60f).Within(0.05f));
            rig.Solver.Weight = 0f;
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(30f).Within(0.05f));
        }

        [Test]
        public void SetChain_MeasuresLimitsFromThePoseBeforeIK()
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.up;
            hinge.hingeMinAngle = -30f;
            hinge.hingeMaxAngle = 30f;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.Step(1f);
            rig.Solver.SetChain(rig.Joints);
            rig.Solver.Step(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.EqualTo(30f).Within(0.05f));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void InterpolatedPose_ReturnsToThePoseBeforeIKAtZeroWeight(bool animated)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.UpdateMode = UpdateMode.FixedUpdate;
            rig.Solver.Interpolate = true;
            Quaternion expected = Quaternion.identity;
            for (int frame = 0; frame < 3; frame++)
            {
                Invoke(rig.Solver, "FixedUpdate");
                if (animated)
                {
                    expected = Quaternion.Euler(10f, 5f * frame, 0f);
                    rig.Joints[0].localRotation = expected;
                }
                Invoke(rig.Solver, "LateUpdate");
                Assert.That(Vector3.Angle(Vector3.right, rig.Aim.forward), Is.LessThan(0.1f));
            }
            rig.Solver.Weight = 0f;
            Invoke(rig.Solver, "LateUpdate");
            Assert.That(Quaternion.Angle(rig.Joints[0].localRotation, expected), Is.LessThan(0.05f));
        }

        [TestCase(UpdateMode.Manual, ApplyMode.Automatic, false)]
        [TestCase(UpdateMode.LateUpdate, ApplyMode.Manual, false)]
        [TestCase(UpdateMode.LateUpdate, ApplyMode.Manual, true)]
        public void ManualModes_OnlyMoveJointsWhenAScriptAsks(UpdateMode updateMode, ApplyMode applyMode, bool limited)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.up;
            hinge.hingeMinAngle = -180f;
            hinge.hingeMaxAngle = 180f;
            hinge.limitSpeed = limited;
            hinge.maxAngularSpeed = 1000f;
            rig.Target.position = Vector3.right * 10f;
            rig.Solver.UpdateMode = updateMode;
            rig.Solver.ApplyMode = applyMode;
            rig.Solver.Solve();
            rig.Solver.Apply(1f);
            rig.Solver.Weight = 0f;
            Invoke(rig.Solver, "LateUpdate");
            Assert.That(Vector3.Angle(Vector3.right, rig.Aim.forward), Is.LessThan(0.1f));
            rig.Solver.Apply(1f);
            Assert.That(Vector3.Angle(Vector3.forward, rig.Aim.forward), Is.LessThan(0.1f));
        }

        [TestCase(0.2f)]
        [TestCase(0.05f)]
        public void SmallAngles_AreCorrected(float angle)
        {
            using var rig = new Rig(1);
            rig.Aim.localPosition = Vector3.zero;
            rig.Solver.Tolerance = 0.01f;
            rig.Target.position = Quaternion.Euler(0f, angle, 0f) * Vector3.forward * 10f;
            rig.Solver.Step(1f);
            Vector3 toTarget = rig.Target.position.normalized;
            Assert.That(Vector3.Cross(rig.Aim.forward, toTarget).magnitude * Mathf.Rad2Deg, Is.LessThan(0.01f));
        }

        [TestCase(80f, 3f)]
        [TestCase(150f, 8f)]
        public void TargetPassingBehind_DoesNotFlipTheAim(float maxAimAngle, float largestTurn)
        {
            using var rig = new Rig(3);
            rig.Solver.MaxAimAngle = maxAimAngle;
            Vector3 previous = Vector3.zero;
            // The target passes 2 meters behind at walking speed, 60 times per second.
            for (float x = 4f; x > -4f; x -= 1.4f / 60f)
            {
                rig.Target.position = new Vector3(x, rig.Aim.position.y, -2f);
                rig.Solver.Step(1f / 60f);
                if (previous != Vector3.zero)
                {
                    Assert.That(Vector3.Angle(previous, rig.Aim.forward), Is.LessThan(largestTurn), "at x = " + x);
                }
                previous = rig.Aim.forward;
            }
        }

        [Test]
        public void TargetComingCloserThanTheMuzzle_DoesNotJump()
        {
            using var rig = new Rig(2);
            rig.Aim.localPosition = new Vector3(0.1f, 0.1f, 0.8f);
            rig.Solver.MaxAimAngle = 90f;
            Quaternion previous = Quaternion.identity;
            for (float distance = 3f; distance > 0.3f; distance -= 0.01f)
            {
                rig.Target.position = Quaternion.Euler(0f, 45f, 0f) * Vector3.forward * distance + Vector3.up * 0.4f;
                rig.Solver.Step(1f / 60f);
                Quaternion rotation = rig.Joints[1].rotation;
                if (distance < 3f)
                {
                    Assert.That(Quaternion.Angle(previous, rotation), Is.LessThan(2f), "at distance " + distance);
                }
                previous = rotation;
            }
            Assert.That(Quaternion.Angle(previous, Quaternion.identity), Is.GreaterThan(10f), "The chain must keep facing the target.");
        }

        [TestCase(false)]
        [TestCase(true)]
        public void JointAtItsLimit_LeavesTheRestToTheOthers(bool rolls)
        {
            using var rig = new Rig(2);
            AddBallSocket(rig.Joints[1], 30f);
            rig.Solver.Joints[0].weight = 0.1f;
            rig.Solver.Joints[1].weight = 0.9f;
            rig.Target.position = Quaternion.Euler(0f, 90f, 0f) * Vector3.forward * 10f;
            if (rolls)
            {
                // The joint that cannot turn further toward the target can still roll toward the pole.
                rig.Pole.position = new Vector3(0f, 10f, 3f);
                rig.Solver.PoleTarget = rig.Pole;
                rig.Solver.PoleWeight = 1f;
            }
            rig.Solver.Step(1f);
            Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
            Quaternion limited = rig.Joints[1].localRotation;
            Assert.That(2f * Mathf.Atan2(limited.y, limited.w) * Mathf.Rad2Deg, Is.EqualTo(30f).Within(0.3f));
        }

        [Test]
        public void TargetBeyondTheJointLimits_DoesNotMakeJointsJump()
        {
            using var rig = new Rig(4);
            rig.Aim.localPosition = Vector3.zero;
            foreach (Transform joint in rig.Joints)
            {
                AddBallSocket(joint, 25f);
            }
            Vector3 center = rig.Aim.position;
            var previous = new Quaternion[rig.Joints.Length];
            for (float angle = -130f; angle <= 130f; angle += 0.1f)
            {
                float elevation = 25f * Mathf.Sin((angle + 130f) * 0.07f);
                rig.Target.position = center + Quaternion.Euler(elevation, angle, 0f) * Vector3.forward * 5f;
                foreach (Transform joint in rig.Joints)
                {
                    joint.localRotation = Quaternion.identity;
                }
                rig.Solver.Step(1f / 60f);
                for (int i = 0; i < rig.Joints.Length; i++)
                {
                    if (angle > -130f)
                    {
                        Assert.That(Quaternion.Angle(previous[i], rig.Joints[i].localRotation), Is.LessThan(2f), "at angle " + angle);
                    }
                    previous[i] = rig.Joints[i].localRotation;
                }
            }
        }

        [TestCase(1f, 1f)]
        [TestCase(0.2f, 0.8f)]
        public void YawAndPitchHinges_ReachTheTargetInOneIteration(float yawWeight, float pitchWeight)
        {
            using var rig = new Rig(2);
            rig.Aim.localPosition = new Vector3(0.04f, 0.05f, 0.6f);
            AddHinge(rig.Joints[0], Vector3.up, 180f);
            AddHinge(rig.Joints[1], Vector3.right, 80f);
            rig.Solver.Joints[0].weight = yawWeight;
            rig.Solver.Joints[1].weight = pitchWeight;
            foreach (float yaw in new[] { 20f, 100f, -170f })
            {
                foreach (Transform joint in rig.Joints)
                {
                    joint.localRotation = Quaternion.identity;
                }
                rig.Target.position = Quaternion.Euler(-35f, yaw, 0f) * Vector3.forward * 8f;
                rig.Solver.Step(1f);
                Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
                Assert.That(rig.Solver.LastSolution.IterationsUsed, Is.EqualTo(1));
            }
        }

        [Test]
        public void RuntimeReferences_CanChangeOrDisappearSafely()
        {
            using var rig = new Rig(3);
            rig.Solver.Solve();
            rig.Solver.Target = null;
            Assert.That(rig.Solver.Solve(), Is.False);
            rig.Solver.Target = rig.Target;
            rig.Solver.AimTransform = rig.Joints[2];
            Assert.That(rig.Solver.Solve(), Is.True);
            rig.Solver.SetChain(new[] { rig.Joints[0], rig.Joints[1] });
            Assert.That(rig.Solver.Solve(), Is.True);
            Assert.That(rig.Solver.LastSolution.JointCount, Is.EqualTo(2));
            Object.DestroyImmediate(rig.Joints[2].gameObject);
            Assert.That(rig.Solver.Solve(), Is.False);
            rig.Solver.AimTransform = rig.Joints[1];
            Assert.That(rig.Solver.Solve(), Is.True);
            Object.DestroyImmediate(rig.Joints[1].gameObject);
            Assert.That(rig.Solver.Solve(), Is.False);
        }

        [Test]
        public void RepeatedEvaluation_FromAnAuthoredPoseDoesNotDrift()
        {
            using var rig = new Rig(3);
            rig.Solver.SolveFromReferencePose = true;
            rig.Solver.Step(1f);
            Quaternion first = rig.Joints[0].rotation;
            for (int i = 0; i < 100; i++) rig.Solver.Step(1f);
            Assert.That(Quaternion.Angle(first, rig.Joints[0].rotation), Is.LessThan(0.05f));
            Assert.That(rig.Solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
        }

        private static void Invoke(AimIKSolver solver, string method)
        {
            typeof(OpenIKSolverBase).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic).Invoke(solver, null);
        }

        private static void AddBallSocket(Transform joint, float limit)
        {
            var ball = joint.gameObject.AddComponent<BallSocketIKJoint>();
            ball.constraintAxis = Vector3.up;
            ball.swingPitchHalfAngle = limit;
            ball.swingYawHalfAngle = limit;
            ball.twistHalfAngle = limit;
        }

        private static void AddHinge(Transform joint, Vector3 axis, float limit)
        {
            var hinge = joint.gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = axis;
            hinge.hingeMinAngle = -limit;
            hinge.hingeMaxAngle = limit;
        }

        private sealed class Rig : IDisposable
        {
            private readonly GameObject _root = new("Aim test");
            public readonly Transform[] Joints;
            public readonly Transform Aim, Target, Pole;
            public readonly AimIKSolver Solver;

            public Rig(int count)
            {
                Joints = new Transform[count];
                Transform parent = _root.transform;
                for (int i = 0; i < count; i++)
                {
                    Joints[i] = new GameObject("Joint " + i).transform;
                    Joints[i].SetParent(parent, false);
                    Joints[i].localPosition = i == 0 ? Vector3.zero : Vector3.up * 0.3f;
                    parent = Joints[i];
                }
                Aim = new GameObject("Muzzle").transform;
                Aim.SetParent(parent, false);
                Aim.localPosition = new Vector3(0.3f, 0.1f, 0.4f);
                Target = new GameObject("Target").transform;
                Target.SetParent(_root.transform);
                Target.position = new Vector3(4f, 2f, 6f);
                Pole = new GameObject("Pole").transform;
                Pole.SetParent(_root.transform);
                Solver = _root.AddComponent<AimIKSolver>();
                Solver.Target = Target;
                Solver.AimTransform = Aim;
                Solver.SetChain(Joints);
            }

            public void Dispose() => Object.DestroyImmediate(_root);
        }
    }
}
