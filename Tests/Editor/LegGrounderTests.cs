using System;
using System.Collections.Generic;
using System.Reflection;
using System.Text.RegularExpressions;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.TestTools.Constraints;
using Is = NUnit.Framework.Is;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    public class LegGrounderTests
    {
        private const float PositionEpsilon = 2e-3f;
        private const float DeltaTime = 1f / 60f;

        // Far from anything else in the open scene, so the probes only see this test's ground.
        private static readonly Vector3 Origin = new(500f, 0f, 500f);

        [Test]
        public void FlatGroundAtRootHeight_LeavesPoseUnchanged()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            Vector3 left = rig.LeftAnkle.position, right = rig.RightAnkle.position;

            rig.Grounder.Step(DeltaTime);

            Assert.That(Vector3.Distance(rig.LeftAnkle.position, left), Is.LessThan(PositionEpsilon));
            Assert.That(Vector3.Distance(rig.RightAnkle.position, right), Is.LessThan(PositionEpsilon));
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f).Within(PositionEpsilon));
        }

        [Test]
        public void RaisedGroundUnderOneFoot_LiftsThatFootOntoIt()
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f);
            Vector3 right = rig.RightAnkle.position;

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + 0.1f + Rig.AnkleHeight).Within(PositionEpsilon));
            Assert.That(Vector3.Distance(rig.RightAnkle.position, right), Is.LessThan(PositionEpsilon));
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f).Within(PositionEpsilon));
        }

        [Test]
        public void LowerGroundUnderOneFoot_LowersTheHipsSoTheLegReaches()
        {
            using var rig = new Rig();
            rig.AddGround(-0.15f, 0f);

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-0.15f).Within(PositionEpsilon));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y - 0.15f + Rig.AnkleHeight).Within(PositionEpsilon));
            Assert.That(rig.RightAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [Test]
        public void SwingingFoot_KeepsItsAnimatedHeightAboveTheGround()
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f);
            rig.Grounder.Initialize();
            // Lift the left foot as an animation would during a swing.
            rig.LeftKnee.localRotation = Quaternion.Euler(-60f, 0f, 0f);
            float swingHeight = rig.LeftAnkle.position.y;

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.Legs[0].ContactWeight, Is.EqualTo(0f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(swingHeight + 0.1f).Within(PositionEpsilon));
        }

        [Test]
        public void LowSwingOverFlatGround_KeepsItsAnimatedHeight()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            // Swing the left leg forward so the heel passes a few centimeters above the ground.
            rig.LeftKnee.parent.localRotation = Quaternion.Euler(-30f, 0f, 0f);
            Vector3 swing = rig.LeftAnkle.position;

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.Legs[0].ContactWeight, Is.InRange(0.05f, 0.95f));
            Assert.That(Vector3.Distance(rig.LeftAnkle.position, swing), Is.LessThan(PositionEpsilon));
        }

        [Test]
        public void FootSkimmingTowardAStep_RisesBeforeItsToesReachTheEdge()
        {
            using var rig = new Rig();
            // A 15 centimeter step, 38 centimeters ahead of the left ankle and beyond the toes.
            rig.AddStepUnderLeft(0.38f, 0f, 0.15f, 0f);
            Transform character = rig.Grounder.transform;

            // Carry the foot forward at swing speed with its sole on the ground, as a walk that keeps its
            // toes low does, so its height alone reads as planted.
            for (int i = 0; i < 4; i++)
            {
                character.position += Vector3.forward * (2.4f * DeltaTime);
                rig.Animate();
            }

            // The toes are still short of the edge, and the foot is already most of the way up.
            Assert.That(rig.LeftAnkle.position.z - Origin.z + 0.2f, Is.LessThan(0.38f));
            Assert.That(rig.LeftAnkle.position.y, Is.GreaterThan(Origin.y + 0.1f + Rig.AnkleHeight));
        }

        [Test]
        public void StraightLeg_KeepsItsKneeForwardWhenTheGroundRaisesTheFoot()
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f);
            rig.Grounder.Initialize();
            // Overextend the animated knee slightly, as a retargeted stride can.
            rig.LeftKnee.localRotation = Quaternion.Euler(-9f, 0f, 0f);

            rig.Grounder.Step(DeltaTime);

            Transform hip = rig.LeftKnee.parent;
            Vector3 bend = Vector3.ProjectOnPlane(rig.LeftKnee.position - hip.position, rig.LeftAnkle.position - hip.position);
            Assert.That(Vector3.Dot(bend, Vector3.forward), Is.GreaterThan(0.02f));
            Assert.That(rig.Grounder.Legs[0].solver.LastSolution.FinalError, Is.LessThan(PositionEpsilon));
            // The knee bends back through straight. The thigh does not twist half a turn to get there.
            Assert.That(Vector3.Dot(hip.rotation * Vector3.right, Vector3.right), Is.GreaterThan(0.9f));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void AnimatedKneePole_OnlyMovesTheAssignedPoleWhenEnabled(bool animatePole)
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f);
            LegGrounder.Leg leg = rig.Grounder.Legs[0];
            Transform pole = new GameObject("Knee pole").transform;
            pole.SetParent(leg.solver.transform, false);
            pole.position = leg.solver.ChainJoints[0].position + Vector3.back;
            Vector3 initialPolePosition = pole.position;
            leg.solver.AddPole(leg.solver.ChainJoints[1], pole);
            leg.animateKneePole = animatePole;
            rig.Grounder.Initialize();

            rig.Grounder.Step(DeltaTime);

            if (animatePole)
            {
                Assert.That(pole.position.z, Is.GreaterThan(Origin.z));
                Assert.That(rig.LeftKnee.position.z, Is.GreaterThan(Origin.z));
            }
            else
            {
                Assert.That(pole.position, Is.EqualTo(initialPolePosition));
                Assert.That(rig.LeftKnee.position.z, Is.LessThan(Origin.z));
            }
            Assert.That(leg.solver.LastSolution.FinalError, Is.LessThan(PositionEpsilon));
        }

        [Test]
        public void StraightLegWithAnimatedKneePole_KeepsItsKneeDirectionWhileTheAnimationTurnsIt()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            AddAnimatedKneePole(rig);
            rig.Grounder.Initialize();
            rig.Animate();
            float start = KneeSwivel(rig);

            // The animation turns the straight leg around its length, as a foot does at push-off.
            Transform hip = rig.LeftKnee.parent;
            for (int frame = 1; frame <= 5; frame++)
            {
                rig.RestorePose();
                hip.localRotation = Quaternion.AngleAxis(5f * frame, Vector3.up);
                rig.Grounder.Step(DeltaTime);
            }

            Assert.That(Mathf.Abs(Mathf.DeltaAngle(start, KneeSwivel(rig))), Is.LessThan(3f));
        }

        [Test]
        public void BentLegWithAnimatedKneePole_FollowsTheAnimatedKneeDirection()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            AddAnimatedKneePole(rig);
            rig.Grounder.Initialize();

            Transform hip = rig.LeftKnee.parent;
            float animated = 0f;
            for (int frame = 1; frame <= 5; frame++)
            {
                rig.RestorePose();
                hip.localRotation = Quaternion.AngleAxis(5f * frame, Vector3.up) * Quaternion.Euler(-30f, 0f, 0f);
                rig.LeftKnee.localRotation = Quaternion.Euler(60f, 0f, 0f);
                animated = KneeSwivel(rig);
                rig.Grounder.Step(DeltaTime);
            }

            Assert.That(Mathf.Abs(Mathf.DeltaAngle(animated, KneeSwivel(rig))), Is.LessThan(1f));
        }

        // The scale of a rig can change while the character walks and a knee is overstretched.
        [Test]
        public void Initialize_KeepsTheKneeDirection()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            AddAnimatedKneePole(rig);
            rig.Grounder.Step(DeltaTime);

            rig.RestorePose();
            rig.LeftKnee.localRotation = Quaternion.Euler(-15f, 0f, 0f);
            Assert.That(rig.Grounder.Initialize(), Is.True);
            rig.Grounder.Step(DeltaTime);

            Assert.That(Mathf.Abs(KneeSwivel(rig)), Is.LessThan(5f));
        }

        // Gives the left leg a knee pole that the grounder turns as the animated knee bends.
        private static void AddAnimatedKneePole(Rig rig)
        {
            LegGrounder.Leg leg = rig.Grounder.Legs[0];
            Transform pole = new GameObject("Knee pole").transform;
            pole.SetParent(leg.solver.transform, false);
            pole.position = leg.solver.ChainJoints[0].position + Vector3.forward;
            leg.solver.AddPole(leg.solver.ChainJoints[1], pole);
            leg.animateKneePole = true;
        }

        // The left knee's direction around the line from the hip to the ankle, in degrees from forward.
        private static float KneeSwivel(Rig rig)
        {
            Transform hip = rig.LeftKnee.parent;
            Vector3 axis = rig.LeftAnkle.position - hip.position;
            Vector3 bend = Vector3.ProjectOnPlane(rig.LeftKnee.position - hip.position, axis);
            Vector3 forward = Vector3.ProjectOnPlane(Vector3.forward, axis);
            return Vector3.SignedAngle(forward, bend, axis);
        }

        [Test]
        public void PlantedFootOnASlope_TiltsToTheSurface()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f, leftSlope: 15f);

            rig.Grounder.Step(DeltaTime);

            Assert.That(Vector3.Angle(rig.LeftAnkle.up, rig.Grounder.Legs[0].GroundNormal), Is.LessThan(0.5f));
            Assert.That(Vector3.Angle(rig.Grounder.Legs[0].GroundNormal, Vector3.up), Is.EqualTo(15f).Within(0.5f));
        }

        [Test]
        public void PlantedFootOnBentToes_RestsItsToesOnTheGround()
        {
            using var rig = new Rig(withToes: true);
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            Vector3 tip = rig.LeftToes.InverseTransformPoint(rig.LeftAnkle.position + new Vector3(0f, -Rig.AnkleHeight, 0.2f));
            // Point the left foot down as at push-off, with the toes bent up to lie flat. A rigid sole
            // would rest on the toe tip and hold the bent toes above the ground.
            const float roll = 35f;
            rig.LeftAnkle.localRotation = Quaternion.Euler(roll, 0f, 0f);
            rig.LeftToes.localRotation = Quaternion.Euler(-roll, 0f, 0f);
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.LeftToes.TransformPoint(tip).y, Is.EqualTo(Origin.y).Within(PositionEpsilon));
            Assert.That(Vector3.Angle(rig.LeftToes.forward, Vector3.forward), Is.LessThan(0.5f));
        }

        [Test]
        public void TrailingFootOutOfReach_LiftsItsHeelInsteadOfLoweringTheHips()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SwingLeftLeg(rig, 20f);
            PlantBothFeet(rig);

            // The trailing share eases in over a few frames, so step until it settles.
            for (int i = 0; i < 10; i++)
            {
                rig.RestorePose();
                SwingLeftLeg(rig, 20f);
                PlantBothFeet(rig);
                rig.Grounder.Step(DeltaTime);
            }

            // The foot pivots on the front of its sole, so the toe tip stays on the ground and the heel rises.
            Vector3 tip = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, 0.2f));
            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            Assert.That(rig.Grounder.HipsOffset, Is.GreaterThan(-0.005f));
            Assert.That(tip.y, Is.EqualTo(Origin.y).Within(PositionEpsilon));
            Assert.That(heel.y, Is.GreaterThan(Origin.y + 0.02f));
        }

        [Test]
        public void TrailingFootOutOfReach_WithoutToeLift_LowersTheHips()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);
            SwingLeftLeg(rig, 20f);
            PlantBothFeet(rig);

            rig.Grounder.Step(DeltaTime);

            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(-0.03f));
            Assert.That(heel.y, Is.EqualTo(Origin.y).Within(PositionEpsilon));
        }

        [Test]
        public void TrailingFootWithToesOutOfReach_PivotsOnTheToeJointAndKeepsTheToesFlat()
        {
            using var rig = new Rig(withToes: true);
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SwingLeftLeg(rig, 20f);
            PlantBothFeet(rig);
            Vector3 tip = rig.LeftToes.InverseTransformPoint(rig.LeftAnkle.position + new Vector3(0f, -Rig.AnkleHeight, 0.2f));

            // The trailing share eases in over a few frames, so step until it settles.
            for (int i = 0; i < 10; i++)
            {
                rig.RestorePose();
                SwingLeftLeg(rig, 20f);
                PlantBothFeet(rig);
                rig.Grounder.Step(DeltaTime);
            }

            // The toe joint stays 5 centimeters above the ground and the toes bend back to lie flat on it.
            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            Assert.That(rig.Grounder.HipsOffset, Is.GreaterThan(-0.005f));
            Assert.That(rig.LeftToes.position.y, Is.EqualTo(Origin.y + 0.05f).Within(PositionEpsilon));
            Assert.That(rig.LeftToes.TransformPoint(tip).y, Is.EqualTo(Origin.y).Within(PositionEpsilon));
            Assert.That(Vector3.Angle(rig.LeftToes.forward, Vector3.forward), Is.LessThan(0.5f));
            Assert.That(heel.y, Is.GreaterThan(Origin.y + 0.02f));
        }

        [Test]
        public void LeadingFootOutOfReach_KeepsItsHeelAndLowersTheHips()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SwingLeftLeg(rig, -20f);
            PlantBothFeet(rig);

            rig.Grounder.Step(DeltaTime);

            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(-0.03f));
            Assert.That(heel.y, Is.EqualTo(Origin.y).Within(PositionEpsilon));
        }

        [Test]
        public void TrailingFootWithBentToes_LiftsItsHeelOnlyAsFarAsTheToesCanStillBend()
        {
            using var rig = new Rig(withToes: true);
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 45f);
            SwingLeftLeg(rig, 20f);
            // The animation already bends the toes up 35 degrees, leaving 10 degrees of Max Toe Lift.
            rig.LeftToes.localRotation = Quaternion.Euler(-35f, 0f, 0f);
            PlantBothFeet(rig);

            rig.Grounder.Step(DeltaTime);

            float toeBend = Vector3.Angle(rig.LeftAnkle.forward, rig.LeftToes.forward);
            float heelLift = Vector3.Angle(rig.LeftAnkle.forward, Vector3.ProjectOnPlane(rig.LeftAnkle.forward, Vector3.up));
            Assert.That(toeBend, Is.LessThanOrEqualTo(45.5f));
            Assert.That(heelLift, Is.InRange(1f, 10.5f));
            // The heel lift falls short, so the hips come down for the rest.
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(-0.005f));
        }

        [Test]
        public void ReleasedTrailingFoot_LeavesTheGroundInsteadOfLoweringTheHips()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);
            SwingLeftLeg(rig, 20f);
            PlantBothFeet(rig);
            rig.Grounder.Legs[0].Release = 1f;

            rig.Grounder.Step(DeltaTime);

            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            Assert.That(rig.Grounder.HipsOffset, Is.GreaterThan(-0.005f));
            Assert.That(heel.y, Is.GreaterThan(Origin.y + 0.01f));
            Assert.That(LegExtension(rig, 0), Is.LessThanOrEqualTo(MaxLegExtension(rig) + 1e-3f));
        }

        [Test]
        public void MovingUphill_TrailingFootAloneOutOfReach_LeavesTheGroundInsteadOfLoweringTheHips()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.UphillLead = 1f;
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);

            // As at a run's push-off: the left foot trails on the ground while the right foot swings.
            ClimbWithLegsApart(rig, 20f, 0f, 1f, 0f, 30);

            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            float groundHeight = rig.Grounder.Root.position.y;
            Assert.That(rig.Grounder.HipsOffset, Is.GreaterThan(-0.005f));
            Assert.That(heel.y, Is.GreaterThan(groundHeight + 0.01f));
            Assert.That(LegExtension(rig, 0), Is.LessThanOrEqualTo(MaxLegExtension(rig) + 1e-3f));
        }

        [Test]
        public void MovingUphill_TrailingFootWithAFootPlantedAhead_StaysOnTheGround()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.UphillLead = 1f;
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);

            // As in a walk's double support: the right foot is planted under the hips.
            ClimbWithLegsApart(rig, 20f, 0f, 1f, 1f, 30);

            Vector3 heel = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, -0.08f));
            float groundHeight = rig.Grounder.Root.position.y;
            Assert.That(heel.y, Is.EqualTo(groundHeight).Within(PositionEpsilon));
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(-0.03f));
        }

        [Test]
        public void MovingUphill_ReleasedTrailingFoot_StaysReleasedWhenAFootLandsAhead()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.UphillLead = 1f;
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);
            ClimbWithLegsApart(rig, 20f, 0f, 1f, 0f, 30);
            float released = rig.Grounder.HipsOffset;

            // The right foot lands under the hips while the left foot is still planted behind them.
            ClimbWithLegsApart(rig, 20f, 0f, 1f, 1f, 5);

            // The hips do not dip to put the trailing foot back on the ground, which would lower them by
            // about 5 centimeters.
            Assert.That(rig.Grounder.HipsOffset, Is.GreaterThan(released - 0.01f));
        }

        [Test]
        public void MovingUphill_LeavesTheScriptReleaseUnchanged()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.UphillLead = 1f;
            rig.Grounder.Initialize();
            SetMaxToeLift(rig, 0f);

            ClimbWithLegsApart(rig, 20f, 0f, 1f, 0f, 30);

            Assert.That(rig.Grounder.Legs[0].Release, Is.EqualTo(0f));
        }

        [Test]
        public void MovingUpSteps_HipsFollowTheLeadingFootOnceTheTrailingFootLifts()
        {
            using var rig = new Rig();
            // The left foot stands on a 12 centimeter step under the hips while the right foot, behind them,
            // has lifted from the lower one.
            rig.AddGround(0.12f, 0f);
            rig.Grounder.UphillLead = 1f;
            rig.Grounder.Initialize();

            ClimbWithLegsApart(rig, 0f, 20f, 1f, 0f, 30);

            // The hips rise onto the higher step.
            float groundHeight = rig.Grounder.Root.position.y;
            float leftSole = rig.LeftAnkle.position.y - Rig.AnkleHeight;
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0.12f).Within(0.01f));
            Assert.That(leftSole, Is.EqualTo(groundHeight + 0.12f).Within(PositionEpsilon));
        }

        [Test]
        public void WithoutUphillLead_MovingUpSteps_HipsStayAtTheLowestFoot()
        {
            using var rig = new Rig();
            rig.AddGround(0.12f, 0f);
            rig.Grounder.UphillLead = 0f;
            rig.Grounder.Initialize();

            ClimbWithLegsApart(rig, 0f, 20f, 1f, 0f, 30);

            // The hips move as on level ground and follow the lowest foot, the swinging one.
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f).Within(0.01f));
        }

        [Test]
        public void MovingUpSteps_HipsStayAtTheLowerStepWhileTheTrailingFootStandsOnIt()
        {
            using var rig = new Rig();
            rig.AddGround(0.12f, 0f);
            rig.Grounder.Initialize();

            // Both feet are planted, as in a walk's double support.
            ClimbWithLegsApart(rig, 0f, 20f, 1f, 1f, 30);

            // The trailing foot keeps the hips at the lower step and stays on it.
            float groundHeight = rig.Grounder.Root.position.y;
            Vector3 toes = rig.RightAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, 0.2f));
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(0.01f));
            Assert.That(toes.y, Is.EqualTo(groundHeight).Within(PositionEpsilon));
        }

        [Test]
        public void StandingOnASlope_WithTrailingStartAtTheHip_LiftsTheHeels()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f, leftSlope: 15f, rightSlope: 15f);
            rig.Grounder.Initialize();
            rig.Grounder.TrailingStart = 0f;
            rig.Grounder.FullyTrailing = 0.15f;
            SwingLeftLeg(rig, 5f);
            SwingLeg(rig.RightAnkle, 5f);
            PlantBothFeet(rig);

            rig.Grounder.Step(DeltaTime);

            // Feet 7 centimeters behind the hips now trail, so they reach the slope with their heels up.
            Vector3 slopeUp = Quaternion.Euler(-15f, 0f, 0f) * Vector3.up;
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, slopeUp), Is.GreaterThan(2f));
        }

        [Test]
        public void FullyTrailing_StaysAboveTrailingStart()
        {
            using var rig = new Rig();
            rig.Grounder.FullyTrailing = 0.2f;

            rig.Grounder.TrailingStart = 0.5f;

            Assert.That(rig.Grounder.FullyTrailing, Is.GreaterThan(rig.Grounder.TrailingStart));
        }

        [Test]
        public void StandingOnASlope_WithFeetSlightlyBehindTheHips_KeepsTheFeetFlat()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f, leftSlope: 15f, rightSlope: 15f);
            rig.Grounder.Initialize();
            // The feet stand about 7 centimeters behind the hips, as in a relaxed standing pose.
            SwingLeftLeg(rig, 5f);
            SwingLeg(rig.RightAnkle, 5f);
            PlantBothFeet(rig);

            rig.Grounder.Step(DeltaTime);

            // The feet lie flat on the slope and the hips come down instead of the heels lifting.
            Vector3 slopeUp = Quaternion.Euler(-15f, 0f, 0f) * Vector3.up;
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, slopeUp), Is.LessThan(0.5f));
            Assert.That(Vector3.Angle(rig.RightAnkle.up, slopeUp), Is.LessThan(0.5f));
            Assert.That(rig.Grounder.HipsOffset, Is.LessThan(-0.005f));
        }

        [Test]
        public void WithoutHips_TrailingFootLiftsItsHeelToReachLowerGround()
        {
            using var rig = new Rig();
            rig.AddGround(-0.05f, -0.05f);
            rig.Grounder.Hips = null;
            rig.Grounder.Initialize();

            for (int i = 0; i < 10; i++)
            {
                rig.RestorePose();
                SwingLeftLeg(rig, 20f);
                PlantBothFeet(rig);
                rig.Grounder.Step(DeltaTime);
            }

            Vector3 tip = rig.LeftAnkle.TransformPoint(new Vector3(0f, -Rig.AnkleHeight, 0.2f));
            Assert.That(tip.y, Is.EqualTo(Origin.y - 0.05f).Within(PositionEpsilon));
        }

        [Test]
        public void SwingingFoot_RisesRatherThanStretchingItsLegStraight()
        {
            using var rig = new Rig();
            // Ground far below the left foot, and no hips to lower, so the swinging foot cannot reach it.
            rig.AddGround(-0.3f, 0f);
            rig.Grounder.Hips = null;
            rig.Grounder.Initialize();
            typeof(LegGrounder).GetField("maxLegExtension", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(rig.Grounder, 0.95f);
            rig.Grounder.Legs[0].ContactOverride = 0f;
            rig.Grounder.Legs[1].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            Assert.That(LegExtension(rig, 0), Is.EqualTo(0.95f).Within(1e-3f));
        }

        // Steps the grounder while the character walks forward and up with the ground under it, as up a
        // slope or stairs, with the legs swung apart and each foot's contact given.
        private static void ClimbWithLegsApart(Rig rig, float leftSwing, float rightSwing, float leftContact, float rightContact, int frames)
        {
            Vector3 velocity = new(0f, 0.3f, 1.8f);
            for (int i = 0; i < frames; i++)
            {
                rig.Translate(velocity * DeltaTime);
                rig.RestorePose();
                SwingLeftLeg(rig, leftSwing);
                SwingLeg(rig.RightAnkle, rightSwing);
                rig.Grounder.Legs[0].ContactOverride = leftContact;
                rig.Grounder.Legs[1].ContactOverride = rightContact;
                rig.Grounder.Step(DeltaTime);
            }
        }

        // Hip to ankle distance as a fraction of the leg's length.
        private static float LegExtension(Rig rig, int legIndex)
        {
            IReadOnlyList<Transform> joints = rig.Grounder.Legs[legIndex].solver.ChainJoints;
            float upper = Vector3.Distance(joints[0].position, joints[1].position);
            float lower = Vector3.Distance(joints[1].position, joints[2].position);
            return Vector3.Distance(joints[0].position, joints[2].position) / (upper + lower);
        }

        private static float MaxLegExtension(Rig rig)
        {
            return (float)typeof(LegGrounder).GetField("maxLegExtension", BindingFlags.Instance | BindingFlags.NonPublic)
                .GetValue(rig.Grounder);
        }

        // Swings the left leg about the hip, back for a positive angle, forward for a negative one, and
        // keeps the foot level. The animated ankle ends up above the ground, out of a planted leg's reach.
        private static void SwingLeftLeg(Rig rig, float degrees)
        {
            SwingLeg(rig.LeftAnkle, degrees);
        }

        private static void SwingLeg(Transform ankle, float degrees)
        {
            ankle.parent.parent.localRotation = Quaternion.Euler(degrees, 0f, 0f);
            ankle.rotation = Quaternion.identity;
        }

        private static void PlantBothFeet(Rig rig)
        {
            rig.Grounder.Legs[0].ContactOverride = 1f;
            rig.Grounder.Legs[1].ContactOverride = 1f;
        }

        private static void SetMaxToeLift(Rig rig, float degrees)
        {
            typeof(LegGrounder).GetField("maxToeLift", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(rig.Grounder, degrees);
        }

        [Test]
        public void PlantedFootAcrossAStepEdge_StaysLevel()
        {
            using var rig = new Rig();
            // A 15 centimeter step whose edge passes under the left foot, just ahead of the ankle.
            rig.AddStepUnderLeft(0.05f, 0f, 0.15f, 0f);
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            // The foot rests level on the upper step with its heel past the edge, rather than tilting
            // from one step to the other.
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, Vector3.up), Is.LessThan(0.5f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + 0.15f + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [Test]
        public void PlantedFootAtTheEdgeOfATiltedSlab_FollowsTheSlab()
        {
            using var rig = new Rig();
            // The left ankle stands on a slab tilted 8 degrees sideways. Its edge passes 10 centimeters ahead
            // of the ankle, and the ground beyond it is 20 centimeters lower.
            Quaternion slab = Quaternion.Euler(0f, 0f, 8f);
            rig.AddSupport(new Vector3(-0.12f, 0.2f, -0.4f), new Vector3(0.4f, 1f, 1f), slab);
            rig.AddSupport(new Vector3(-0.12f, 0f, 0.6f), new Vector3(0.4f, 1f, 1f));
            rig.AddSupport(new Vector3(0.12f, 0.2f, 0f), new Vector3(0.2f, 1f, 2f));
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            // The foot rests on the slab instead of pitching down across the drop.
            Vector3 slabUp = slab * Vector3.up;
            Assert.That(Vector3.Angle(rig.Grounder.Legs[0].GroundNormal, slabUp), Is.LessThan(0.5f));
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, slabUp), Is.LessThan(0.5f));
        }

        [Test]
        public void PlantedFootAtALedgeAboveASlope_StaysLevel()
        {
            using var rig = new Rig();
            // Level ground 15 centimeters high under the heel and ankle ends 8 centimeters ahead of the
            // ankle, above a 10 degree slope.
            rig.AddSupport(new Vector3(-0.12f, 0.15f, -0.42f), new Vector3(0.4f, 1f, 1f));
            rig.AddSupport(new Vector3(-0.12f, 0f, 0.6f), new Vector3(0.4f, 1f, 1f), Quaternion.Euler(10f, 0f, 0f));
            rig.AddSupport(new Vector3(0.12f, 0.15f, 0f), new Vector3(0.2f, 1f, 2f));
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            Assert.That(Vector3.Angle(rig.Grounder.Legs[0].GroundNormal, Vector3.up), Is.LessThan(0.5f));
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, Vector3.up), Is.LessThan(0.5f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + 0.15f + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [Test]
        public void PlantedFootOnALowCurb_StaysLevel()
        {
            using var rig = new Rig();
            // A 3 centimeter curb whose edge passes under the left foot, 10 centimeters ahead of the ankle.
            rig.AddStepUnderLeft(0.1f, 0f, 0.03f, 0f);
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            // Without a toe bone the foot rises onto the curb and stays level.
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, Vector3.up), Is.LessThan(0.5f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + 0.03f + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [Test]
        public void PlantedFootAtTheFootOfARamp_TiltsPartWay()
        {
            using var rig = new Rig();
            // Level ground under the heel and ankle meets a 15 degree ramp 5 centimeters ahead of the ankle.
            rig.AddSupport(new Vector3(-0.12f, 0f, -0.45f), new Vector3(0.4f, 1f, 1f));
            Quaternion ramp = Quaternion.Euler(-15f, 0f, 0f);
            Vector3 rampEdge = new(-0.12f, 0f, 0.05f);
            rig.AddSupport(rampEdge + ramp * Vector3.forward * 0.5f, new Vector3(0.4f, 1f, 1f), ramp);
            rig.AddSupport(new Vector3(0.12f, 0f, 0f), new Vector3(0.2f, 1f, 2f));
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            // One continuous surface bends under the sole, so the foot bridges the bend.
            float tilt = Vector3.Angle(rig.Grounder.Legs[0].GroundNormal, Vector3.up);
            Assert.That(tilt, Is.InRange(3f, 12f));
        }

        [Test]
        public void RaisedFeetOnASlope_LiftTheHips()
        {
            using var rig = new Rig();
            // A 15 degree slope 10 centimeters above the Root plane under both feet, as when Root lags behind
            // the terrain.
            rig.AddGround(0.1f, 0.1f, leftSlope: 15f, rightSlope: 15f);

            rig.Grounder.Step(DeltaTime);

            // The hips rise with the feet, so the legs keep their animated bend.
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0.1f).Within(0.005f));
        }

        [Test]
        public void StandingOnADownhillSlope_LowersTheHipsByTheDropAhead()
        {
            using var rig = new Rig();
            // A 15 degree slope through Root that descends ahead of the character.
            rig.AddGround(0f, 0f, leftSlope: -15f, rightSlope: -15f);

            rig.Grounder.Step(DeltaTime);

            // The hips come down by the slope's drop a short way ahead, where a leading foot lands.
            IReadOnlyList<Transform> joints = rig.Grounder.Legs[0].solver.ChainJoints;
            float legLength = Vector3.Distance(joints[0].position, joints[1].position) + Vector3.Distance(joints[1].position, joints[2].position);
            float lead = rig.Grounder.SlopeLookAhead * legLength;
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-lead * Mathf.Tan(15f * Mathf.Deg2Rad)).Within(0.005f));
        }

        [Test]
        public void StandingOnADownhillSlope_WithoutSlopeLookAhead_FollowsTheSlopeUnderRoot()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f, leftSlope: -15f, rightSlope: -15f);
            rig.Grounder.SlopeLookAhead = 0f;

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f).Within(0.005f));
        }

        [Test]
        public void Hips_ComeDownFasterThanTheyRise()
        {
            using var rig = new Rig();
            Transform support = rig.AddSupport(Vector3.zero, new Vector3(5f, 1f, 5f));
            rig.Grounder.HipsSmoothTime = 0.12f;
            // Swinging feet, so no planted leg pulls the hips down when it cannot reach.
            foreach (LegGrounder.Leg leg in rig.Grounder.Legs)
            {
                leg.ContactOverride = 0f;
            }
            rig.Animate();

            support.position -= Vector3.up * 0.1f;
            Physics.SyncTransforms();
            rig.Animate();
            float dropped = -rig.Grounder.HipsOffset;
            for (int i = 0; i < 90; i++)
            {
                rig.Animate();
            }
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-0.1f).Within(PositionEpsilon));

            support.position += Vector3.up * 0.1f;
            Physics.SyncTransforms();
            rig.Animate();
            float risen = rig.Grounder.HipsOffset + 0.1f;

            Assert.That(dropped, Is.GreaterThan(0f));
            Assert.That(dropped, Is.GreaterThan(risen * 1.5f));
        }

        [Test]
        public void RootSteppingUpALedge_HoldsTheHipsHeightOverPlantedFeet()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Grounder.HipsSmoothTime = 0.12f;
            rig.Animate();
            float hipsHeight = rig.Grounder.Hips.position.y;

            // Root steps up a ledge while both feet still stand on the lower ground.
            rig.Grounder.Root.position += Vector3.up * 0.15f;
            rig.Animate();

            // The hips keep their height in the world, so the planted legs do not stretch for the ground.
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-0.15f).Within(0.005f));
            Assert.That(rig.Grounder.Hips.position.y, Is.EqualTo(hipsHeight).Within(0.005f));
        }

        [Test]
        public void PlantedToesOverALowStep_BendUpOntoIt()
        {
            using var rig = new Rig(withToes: true);
            // A 3 centimeter step whose edge passes under the toes, so only the toe tip is above it.
            rig.AddStepUnderLeft(0.15f, 0f, 0.03f, 0f);
            rig.Grounder.Initialize();
            Vector3 tip = rig.LeftToes.InverseTransformPoint(rig.LeftAnkle.position + new Vector3(0f, -Rig.AnkleHeight, 0.2f));
            rig.Grounder.Legs[0].ContactOverride = 1f;

            rig.Grounder.Step(DeltaTime);

            // The foot stays level on the lower ground and the toes bend up to rest on the step.
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight).Within(PositionEpsilon));
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, Vector3.up), Is.LessThan(0.5f));
            Assert.That(rig.LeftToes.TransformPoint(tip).y - Origin.y, Is.InRange(0.03f - 1e-4f, 0.035f));
        }

        [Test]
        public void SwingingToesOverALowStep_RaiseTheFootInsteadOfBending()
        {
            using var rig = new Rig(withToes: true);
            // The same 3 centimeter step under the toes, with the foot swinging over it.
            rig.AddStepUnderLeft(0.15f, 0f, 0.03f, 0f);
            rig.Grounder.Initialize();
            Quaternion animatedToe = rig.LeftToes.localRotation;
            rig.Grounder.Legs[0].ContactOverride = 0f;

            rig.Grounder.Step(DeltaTime);

            // Toes bend onto a step only when the foot is planted. A swinging foot rises so its toes clear it.
            Assert.That(Quaternion.Angle(rig.LeftToes.localRotation, animatedToe), Is.LessThan(0.1f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + 0.03f + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [Test]
        public void ContactCurves_ReadEachLegsAnimatorParameter()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            var controller = new UnityEditor.Animations.AnimatorController();
            try
            {
                controller.AddLayer("Base");
                controller.AddParameter("LeftPlant", AnimatorControllerParameterType.Float);
                var animator = rig.Grounder.gameObject.AddComponent<Animator>();
                animator.runtimeAnimatorController = controller;
                animator.Update(0f);
                animator.SetFloat("LeftPlant", 0f);
                rig.Grounder.Legs[0].contactParameter = "LeftPlant";
                // The controller has no RightPlant parameter.
                rig.Grounder.Legs[1].contactParameter = "RightPlant";

                rig.Grounder.Step(DeltaTime);

                // Both feet stand on the ground, so sole height alone would count both as planted.
                Assert.That(rig.Grounder.Legs[0].ContactWeight, Is.EqualTo(1f));
                Assert.That(rig.Grounder.Legs[1].ContactWeight, Is.EqualTo(1f));

                rig.Grounder.ContactSource = ContactSource.ContactCurves;
                rig.Animate();

                // The left curve says that the foot swings. The right leg has no parameter, so it uses sole
                // height.
                Assert.That(rig.Grounder.Legs[0].ContactWeight, Is.EqualTo(0f));
                Assert.That(rig.Grounder.Legs[1].ContactWeight, Is.EqualTo(1f));
            }
            finally
            {
                Object.DestroyImmediate(controller);
            }
        }

        [TestCase(15f, 0f)]
        [TestCase(-15f, 0f)]
        [TestCase(15f, 0.1f)]
        [TestCase(-15f, 0.1f)]
        public void FootLandingOnASlope_DoesNotAddToeBend(float slope, float smoothing)
        {
            using var rig = new Rig(withToes: true);
            rig.AddGround(0f, 0f, leftSlope: slope);
            rig.Grounder.FootSmoothTime = smoothing;
            rig.Grounder.Initialize();
            rig.Grounder.Legs[0].ContactOverride = 1f;
            Quaternion animatedToe = rig.LeftToes.localRotation;

            rig.Grounder.Step(DeltaTime);

            // The ankle follows the ramp. Toe flexion is only added for an obstacle above that ramp.
            Assert.That(Quaternion.Angle(rig.LeftToes.localRotation, animatedToe), Is.LessThan(0.1f));
        }

        [Test]
        public void SmoothContact_LandingFootSettlesOntoHigherGround()
        {
            using var rig = new Rig();
            float firstFrame = LandOnRaisedGround(rig, out float settled);

            // The foot eases up onto the step instead of jumping there in one frame, and gets there.
            Assert.That(firstFrame, Is.LessThan(Origin.y + 0.1f + Rig.AnkleHeight - 0.02f));
            Assert.That(settled, Is.EqualTo(Origin.y + 0.1f + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        // Swings the left foot over level ground, raises the ground under it by 10 centimeters, and lands it there.
        // Returns the ankle height on the landing frame and, in settled, a second later.
        private static float LandOnRaisedGround(Rig rig, out float settled)
        {
            rig.AddGround(0f, 0f);
            rig.Grounder.FootSmoothTime = 0.1f;
            LegGrounder.Leg left = rig.Grounder.Legs[0];
            left.ContactOverride = 0f;
            for (int i = 0; i < 10; i++)
                rig.Animate();

            rig.AddGround(0.1f, 0f);
            left.ContactOverride = 1f;
            rig.Animate();
            float firstFrame = rig.LeftAnkle.position.y;
            for (int i = 0; i < 60; i++)
                rig.Animate();
            settled = rig.LeftAnkle.position.y;
            return firstFrame;
        }

        [Test]
        public void ZeroWeight_LeavesPoseUnchanged()
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, -0.1f);
            rig.Grounder.Weight = 0f;
            Vector3 left = rig.LeftAnkle.position;

            rig.Grounder.Step(DeltaTime);

            Assert.That(Vector3.Distance(rig.LeftAnkle.position, left), Is.LessThan(1e-5f));
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f));
        }

        [Test]
        public void StepsWithoutAnimation_KeepThePoseUntilWeightIsZero()
        {
            using var rig = new Rig(withToes: true);
            // The left toes bend onto a step, and the hips come down for the lower ground on the right.
            rig.AddStepUnderLeft(0.15f, 0f, 0.03f, -0.1f);
            Transform[] bones = rig.Grounder.Hips.GetComponentsInChildren<Transform>();
            Vector3[] animated = Array.ConvertAll(bones, bone => bone.position);
            Quaternion animatedToes = rig.LeftToes.rotation;
            PlantBothFeet(rig);
            for (int i = 0; i < 30; i++)
            {
                rig.Animate();
            }
            Vector3[] grounded = Array.ConvertAll(bones, bone => bone.position);
            Quaternion groundedToes = rig.LeftToes.rotation;
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-0.1f).Within(PositionEpsilon));
            Assert.That(Quaternion.Angle(animatedToes, groundedToes), Is.GreaterThan(5f));

            for (int i = 0; i < 30; i++)
            {
                rig.Grounder.Step(DeltaTime);
            }
            AssertPose(bones, grounded);
            Assert.That(Quaternion.Angle(rig.LeftToes.rotation, groundedToes), Is.LessThan(0.1f));

            rig.Grounder.Weight = 0f;
            rig.Grounder.Step(DeltaTime);
            AssertPose(bones, animated);
            Assert.That(Quaternion.Angle(rig.LeftToes.rotation, animatedToes), Is.LessThan(0.1f));
        }

        private static void AssertPose(Transform[] bones, Vector3[] expected)
        {
            for (int i = 0; i < bones.Length; i++)
            {
                Assert.That(Vector3.Distance(bones[i].position, expected[i]), Is.LessThan(1e-4f), bones[i].name);
            }
        }

        [Test]
        public void ToesAssignedLater_BendAsFarAsToesAssignedBefore()
        {
            float expected = BendToesOntoStep(false);
            Assert.That(expected, Is.GreaterThan(5f));
            Assert.That(BendToesOntoStep(true), Is.EqualTo(expected).Within(0.1f));
        }

        // Returns how far the left toes bend after a second in which nothing animates them.
        private static float BendToesOntoStep(bool assignLater)
        {
            using var rig = new Rig(withToes: true);
            rig.AddStepUnderLeft(0.15f, 0f, 0.03f, 0f);
            PlantBothFeet(rig);
            Quaternion animated = rig.LeftToes.localRotation;
            if (assignLater)
            {
                rig.Grounder.Legs[0].toes = null;
                rig.Grounder.Step(DeltaTime);
                rig.Grounder.Legs[0].toes = rig.LeftToes;
            }
            for (int i = 0; i < 60; i++)
            {
                rig.Grounder.Step(DeltaTime);
            }
            return Quaternion.Angle(rig.LeftToes.localRotation, animated);
        }

        [Test]
        public void WeightAboveOne_CountsAsOne()
        {
            using var rig = new Rig();
            rig.AddGround(-0.1f, -0.1f);
            // An animated Weight can overshoot, because the clip writes the field itself.
            using (var serialized = new SerializedObject(rig.Grounder))
            {
                serialized.FindProperty("weight").floatValue = 1.5f;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            rig.Animate();
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(-0.1f).Within(PositionEpsilon));
            Assert.That(rig.Grounder.Weight, Is.EqualTo(1f));
        }

        [Test]
        public void MaxStepHeight_LimitsHowFarBelowRootGroundIsFound()
        {
            using var rig = new Rig();
            rig.AddGround(-0.2f, -0.2f);
            rig.Grounder.MaxStepHeight = 0.1f;
            rig.Animate();
            Assert.That(rig.Grounder.Legs[0].HasSupport, Is.False);

            rig.Grounder.MaxStepHeight = 0.3f;
            rig.Animate();
            Assert.That(rig.Grounder.Legs[0].HasSupport, Is.True);

            rig.Grounder.MaxStepHeight = 0f;
            Assert.That(rig.Grounder.MaxStepHeight, Is.EqualTo(0.01f));
        }

        [Test]
        public void MaxFootAngle_LimitsTheTilt()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f, leftSlope: 20f);
            rig.Grounder.MaxFootAngle = 12f;
            rig.Animate();
            Assert.That(Vector3.Angle(rig.LeftAnkle.up, Vector3.up), Is.EqualTo(12f).Within(0.5f));

            rig.Grounder.MaxFootAngle = 100f;
            Assert.That(rig.Grounder.MaxFootAngle, Is.EqualTo(89f));
        }

        [TestCase(0f, 0f)]
        [TestCase(0.1f, 0.15f)]
        public void LookAheadTime_RaisesASwingingFootBeforeAStep(float lookAhead, float expected)
        {
            using var rig = new Rig();
            // A step 15 centimeters high starts 5 centimeters in front of the toes. The feet move at 1.5 meters per second.
            rig.AddStepUnderLeft(0.25f, 0f, 0.15f, 0f);
            rig.Grounder.LookAheadTime = lookAhead;
            rig.Grounder.MaxSupportSpeed = 100f;
            rig.Grounder.Legs[0].ContactOverride = 0f;
            Vector3 stride = Vector3.forward * (1.5f * DeltaTime);
            rig.Grounder.Root.position -= stride;
            rig.Animate();
            rig.Grounder.Root.position += stride;
            rig.Animate();
            Assert.That(rig.Grounder.Legs[0].Offset, Is.EqualTo(expected).Within(PositionEpsilon));

            rig.Grounder.LookAheadTime = -1f;
            Assert.That(rig.Grounder.LookAheadTime, Is.Zero);
        }

        [Test]
        public void ContactWeight_IsIndependentOfTerrainSupport()
        {
            using var rig = new Rig();
            LegGrounder.Leg leg = rig.Grounder.Legs[0];
            leg.ContactOverride = 1f;
            rig.Grounder.Step(DeltaTime);
            Assert.That(leg.ContactWeight, Is.EqualTo(1f));
            Assert.That(leg.HasSupport, Is.False);
            Assert.That(leg.SupportPoint, Is.EqualTo(Vector3.zero));
            rig.Grounder.ResetState();
            Assert.That(leg.ContactWeight, Is.Zero);
            Assert.That(leg.HasSupport, Is.False);
            Assert.That(leg.ContactOverride, Is.EqualTo(1f));
        }

        [Test]
        public void SoleWidth_FindsSupportOutsideTheCentreLine()
        {
            using var rig = new Rig();
            rig.AddSupport(new Vector3(-0.17f, 0.1f, 0f), new Vector3(0.025f, 1f, 1f));
            rig.Grounder.Step(DeltaTime);
            LegGrounder.Leg leg = rig.Grounder.Legs[0];
            Assert.That(leg.HasSupport, Is.True);
            Assert.That(leg.SupportPoint.x, Is.LessThan(rig.LeftAnkle.position.x - 0.03f));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight + 0.1f).Within(PositionEpsilon));
        }

        [TestCase(0.5f, false)]
        [TestCase(2f, false)]
        [TestCase(2f, true)]
        public void CalibratedSole_FollowsCharacterScale(float scale, bool usesReferencePose)
        {
            using var rig = new Rig();
            rig.AddSupport(Vector3.zero, new Vector3(5f, 1f, 5f));
            if (usesReferencePose)
            {
                var referencePose = rig.Grounder.gameObject.AddComponent<IKReferencePose>();
                referencePose.Capture();
                rig.Grounder.Legs[0].solver.ReferencePose = referencePose;
            }
            rig.Grounder.Step(DeltaTime);
            float length = rig.Grounder.Legs[0].Length;

            rig.Grounder.transform.localScale = Vector3.one * scale;
            Assert.That(rig.Grounder.Initialize(), Is.True);
            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.Legs[0].Length, Is.EqualTo(length * scale).Within(PositionEpsilon));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight * scale).Within(PositionEpsilon));
            Assert.That(rig.Grounder.Legs[0].HasSupport, Is.True);
        }

        // The scale of a rig can change while the character walks and a knee is bent.
        [Test]
        public void Initialize_KeepsThePoseAndTheJointLimits()
        {
            using var rig = new Rig();
            var knee = rig.LeftKnee.gameObject.AddComponent<HingeIKJoint>();
            knee.hingeAxis = Vector3.right;
            knee.hingeMinAngle = -5f;
            knee.hingeMaxAngle = 120f;
            rig.AddSupport(Vector3.zero, new Vector3(5f, 1f, 5f));
            rig.Animate();

            Quaternion bent = Quaternion.Euler(60f, 0f, 0f);
            rig.LeftKnee.localRotation = bent;
            rig.Grounder.transform.localScale = Vector3.one * 2f;
            Assert.That(rig.Grounder.Initialize(), Is.True);
            Assert.That(Quaternion.Angle(rig.LeftKnee.localRotation, bent), Is.LessThan(0.1f));

            rig.Animate();
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight * 2f).Within(0.001f));
        }

        [Test]
        public void SetChainOnALegSolver_MeasuresTheLegAgain()
        {
            using var rig = new Rig();
            rig.AddSupport(Vector3.zero, new Vector3(5f, 1f, 5f));
            rig.Animate();
            LegGrounder.Leg leg = rig.Grounder.Legs[0];
            float length = leg.Length;

            // Move the ankle down, so the leg becomes 0.1 meter longer.
            rig.LeftAnkle.position += Vector3.down * 0.1f;
            leg.solver.SetChain(leg.solver.ChainJoints);
            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.enabled, Is.True);
            Assert.That(leg.Length, Is.EqualTo(length + 0.1f).Within(PositionEpsilon));
        }

        [Test]
        public void Calibration_UsesEachFootDirectionAndKeepsDimensions()
        {
            using var rig = new Rig(withToes: true);
            rig.LeftAnkle.rotation = Quaternion.Euler(0f, 30f, 0f);
            LegGrounder.Leg left = rig.Grounder.Legs[0];
            LegGrounder.Leg right = rig.Grounder.Legs[1];
            left.width = 0.16f;
            left.toeLength = 0.3f;
            Assert.That(rig.Grounder.CalibrateFeet(), Is.True);
            Vector3 leftForward = rig.LeftAnkle.rotation * Quaternion.Euler(left.footRotation) * Vector3.forward;
            Vector3 rightForward = rig.RightAnkle.rotation * Quaternion.Euler(right.footRotation) * Vector3.forward;
            Assert.That(Vector3.Angle(leftForward, rightForward), Is.EqualTo(30f).Within(0.1f));
            Assert.That(left.ankleHeight, Is.EqualTo(Rig.AnkleHeight).Within(PositionEpsilon));
            Assert.That(left.width, Is.EqualTo(0.16f));
            Assert.That(left.toeLength, Is.EqualTo(0.3f));
            Assert.That(left.IsCalibrated, Is.True);
        }

        [Test]
        public void LegSolvers_OnlyRunInStepUntilTheGrounderIsDestroyed()
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            solver.UpdateMode = UpdateMode.FixedUpdate;
            solver.ApplyMode = ApplyMode.Manual;
            solver.SolveFromReferencePose = true;
            // A grounder that starts disabled must not leave the feet at their Targets either.
            rig.Grounder.enabled = false;
            Invoke(rig.Grounder, "Awake");
            AssertRunsInStep(solver);

            rig.Grounder.enabled = true;
            Invoke(rig.Grounder, "OnEnable");
            rig.Grounder.enabled = false;
            Invoke(rig.Grounder, "OnDisable");
            AssertRunsInStep(solver);

            // A script runs the solver itself while the grounder is disabled.
            solver.UpdateMode = UpdateMode.LateUpdate;
            solver.ApplyMode = ApplyMode.Manual;
            solver.SolveFromReferencePose = true;
            rig.Grounder.enabled = true;
            Invoke(rig.Grounder, "OnEnable");
            AssertRunsInStep(solver);

            Invoke(rig.Grounder, "OnDestroy");
            Assert.That(solver.UpdateMode, Is.EqualTo(UpdateMode.FixedUpdate));
            Assert.That(solver.ApplyMode, Is.EqualTo(ApplyMode.Manual));
            Assert.That(solver.SolveFromReferencePose, Is.True);
        }

        private static void AssertRunsInStep(SingleChainSolverBase solver)
        {
            Assert.That(solver.UpdateMode, Is.EqualTo(UpdateMode.Manual));
            Assert.That(solver.ApplyMode, Is.EqualTo(ApplyMode.Automatic));
            Assert.That(solver.SolveFromReferencePose, Is.False);
        }

        private static void Invoke(LegGrounder grounder, string method)
        {
            typeof(LegGrounder).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic).Invoke(grounder, null);
        }

        [Test]
        public void InspectorEdits_MakeTheGrounderInitializeAgain()
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f);
            rig.Animate();
            SingleChainSolverBase kept = rig.Grounder.Legs[0].solver;
            SingleChainSolverBase removed = rig.Grounder.Legs[1].solver;

            // Unity replaces every leg when the size of the list changes.
            using (var serialized = new SerializedObject(rig.Grounder))
            {
                serialized.FindProperty("legs").arraySize = 1;
                serialized.FindProperty("root").objectReferenceValue = null;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            rig.Animate();

            Assert.That(rig.Grounder.Root, Is.EqualTo(rig.Grounder.transform));
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight + 0.1f).Within(PositionEpsilon));
            Assert.That(kept.UpdateMode, Is.EqualTo(UpdateMode.Manual));
            Assert.That(removed.UpdateMode, Is.EqualTo(UpdateMode.LateUpdate));
        }

        [Test]
        public void ComponentAddedByScript_CanBeSetUpAfterAwake()
        {
            using var rig = new Rig();
            var grounder = rig.Grounder.gameObject.AddComponent<LegGrounder>();
            Invoke(grounder, "Awake");
            grounder.AddLeg(rig.Grounder.Legs[0].solver);
            grounder.Step(DeltaTime);
            Assert.That(grounder.enabled, Is.True);
            Assert.That(grounder.Legs[0].solver.UpdateMode, Is.EqualTo(UpdateMode.Manual));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void DestroyedJoint_LogsTheReasonAndDisablesTheGrounder(bool keepsAnkle)
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            rig.Animate();
            if (keepsAnkle)
            {
                rig.LeftAnkle.SetParent(rig.Grounder.Hips);
            }
            Object.DestroyImmediate(rig.LeftKnee.gameObject);
            LogAssert.Expect(LogType.Error, "[OpenIK] Leg Grounder disabled: Leg 1 needs a solver with a valid chain and Target.");

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.enabled, Is.False);
        }

        [Test]
        public void DestroyedInnerJointOfALongerLeg_DisablesTheGrounder()
        {
            using var rig = new Rig(solverType: typeof(FABRIKSolver));
            Transform shin = new GameObject("Shin").transform;
            shin.SetParent(rig.LeftKnee, false);
            shin.localPosition = rig.LeftAnkle.localPosition * 0.5f;
            rig.LeftAnkle.SetParent(shin);
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            Rig.SetJoints(solver, solver.ChainJoints[0], rig.LeftKnee, shin, rig.LeftAnkle);
            rig.Grounder.Step(DeltaTime);

            rig.LeftAnkle.SetParent(rig.LeftKnee);
            Object.DestroyImmediate(shin.gameObject);
            LogAssert.Expect(LogType.Error, "[OpenIK] Leg Grounder disabled: Leg 1 needs a solver with a valid chain and Target.");
            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.enabled, Is.False);
        }

        [Test]
        public void TargetRemovedDuringAStep_OnlySkipsItsLeg()
        {
            using var rig = new Rig();
            rig.Animate();
            SingleChainSolverBase right = rig.Grounder.Legs[1].solver;
            rig.Grounder.Legs[0].solver.Solved += _ => right.Target = null;

            rig.Animate();
            rig.Animate();

            Assert.That(rig.Grounder.enabled, Is.True);
        }

        // The grounder sees a change by a script before it runs the solver. An Inspector edit only shows in the solve.
        [TestCase(false)]
        [TestCase(true)]
        public void LegSolverThatBecomesInvalid_DisablesTheGrounder(bool inInspector)
        {
            using var rig = new Rig();
            rig.Animate();
            // This reference pose does not contain the leg.
            var wrongPose = rig.RightAnkle.gameObject.AddComponent<IKReferencePose>();
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            LogAssert.Expect(LogType.Error, new Regex("Two Bone Solver disabled"));
            if (inInspector)
            {
                using var serialized = new SerializedObject(solver);
                serialized.FindProperty("referencePose").objectReferenceValue = wrongPose;
                serialized.ApplyModifiedPropertiesWithoutUndo();
                LogAssert.Expect(LogType.Error, new Regex("Two Bone Solver disabled"));
            }
            else
            {
                solver.ReferencePose = wrongPose;
            }
            LogAssert.Expect(LogType.Error, "[OpenIK] Leg Grounder disabled: Leg 1's solver has a setup problem. See the solver's own message.");

            for (int i = 0; i < 4; i++)
            {
                rig.Animate();
            }

            Assert.That(rig.Grounder.enabled, Is.False);
        }

        [Test]
        public void LegSolverWithAnInvalidSetup_IsNamedInTheMessage()
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.Grounder.Legs[1].solver;
            // Two Bone needs three joints.
            Rig.SetJoints(solver, solver.ChainJoints[0], solver.ChainJoints[2]);
            LogAssert.Expect(LogType.Error, new Regex("Two Bone Solver disabled"));
            LogAssert.Expect(LogType.Error, "[OpenIK] Leg Grounder disabled: Leg 2's solver has a setup problem. See the solver's own message.");

            rig.Grounder.Step(DeltaTime);

            Assert.That(rig.Grounder.enabled, Is.False);
            Assert.That(rig.Grounder.Legs[0].solver.UpdateMode, Is.EqualTo(UpdateMode.LateUpdate));
        }

        [Test]
        public void InvalidSetup_DoesNotTakeOverOtherSolvers()
        {
            using var rig = new Rig();
            SingleChainSolverBase first = rig.Grounder.Legs[0].solver;
            first.UpdateMode = UpdateMode.FixedUpdate;
            rig.Grounder.Legs[1].solver.Target = null;
            Assert.That(rig.Grounder.Initialize(), Is.False);
            Assert.That(first.UpdateMode, Is.EqualTo(UpdateMode.FixedUpdate));
            Assert.That(rig.Grounder.ValidateSetup(out string message), Is.False);
            Assert.That(message, Does.Contain("Leg 2"));
        }

        [Test]
        public void MovingSupport_SettlesUpAndDownWithoutHoldingAnOldHeight()
        {
            using var rig = new Rig();
            Transform support = rig.AddSupport(new Vector3(0f, 0.1f, 0f), new Vector3(5f, 1f, 5f));
            rig.Grounder.FootSmoothTime = 0.1f;
            rig.Animate();
            float start = rig.LeftAnkle.position.y;
            support.position += Vector3.up * 0.1f;
            Physics.SyncTransforms();
            rig.Animate();
            Assert.That(rig.LeftAnkle.position.y, Is.GreaterThan(start));
            Assert.That(rig.LeftAnkle.position.y, Is.LessThan(start + 0.05f));
            for (int i = 0; i < 90; i++)
            {
                rig.Animate();
            }
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight + 0.2f).Within(PositionEpsilon));
            support.position -= Vector3.up * 0.2f;
            Physics.SyncTransforms();
            for (int i = 0; i < 90; i++)
            {
                rig.Animate();
            }
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Origin.y + Rig.AnkleHeight).Within(PositionEpsilon));
        }

        [TestCase(typeof(TwoBoneIKSolver))]
        [TestCase(typeof(FABRIKSolver))]
        [TestCase(typeof(CCDIKSolver))]
        [TestCase(typeof(JacobianIKSolver))]
        public void FootRotation_RespectsAnkleConstraints(Type solverType)
        {
            using var rig = new Rig(solverType: solverType);
            var hinge = rig.LeftAnkle.gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeAxis = Vector3.right;
            hinge.hingeMinAngle = 0f;
            hinge.hingeMaxAngle = 0f;
            Quaternion local = rig.LeftAnkle.localRotation;
            rig.AddGround(0.1f, 0f, leftSlope: 15f);
            rig.Grounder.Step(DeltaTime);
            Assert.That(Quaternion.Angle(local, rig.LeftAnkle.localRotation), Is.LessThan(0.1f));
            Assert.That(rig.Grounder.Legs[0].solver.LastSolution.WriteEndRotation, Is.True);
        }

        [TestCase(0f)]
        [TestCase(1f / 60f)]
        public void HipPreparation_RespectsJointSpeedLimits(float deltaTime)
        {
            using var rig = new Rig();
            rig.AddGround(0.1f, 0f, leftSlope: 15f);
            var rotations = new List<Quaternion>();
            var joints = rig.Grounder.Legs[0].solver.ChainJoints;
            foreach (Transform joint in joints)
            {
                var limit = joint.gameObject.AddComponent<BallSocketIKJoint>();
                limit.swingPitchHalfAngle = 180f;
                limit.swingYawHalfAngle = 180f;
                limit.limitSpeed = true;
                limit.maxAngularSpeed = 5f;
                rotations.Add(joint.localRotation);
            }
            rig.Grounder.Step(deltaTime);
            for (int i = 0; i < joints.Count; i++)
            {
                Assert.That(Quaternion.Angle(rotations[i], joints[i].localRotation), Is.LessThanOrEqualTo(5f * deltaTime + 0.05f));
            }
        }

        [Test]
        public void GroundedSolve_DoesNotWriteJointTransformsBeforeApply()
        {
            using var rig = new Rig();
            rig.Grounder.Initialize();
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            Vector3 ankle = rig.LeftAnkle.position;
            Quaternion hip = solver.ChainJoints[0].rotation;
            solver.Target.position += Vector3.up * 0.1f;
            Assert.That(solver.SolveWithEndRotation(Quaternion.Euler(10f, 0f, 0f), Quaternion.Euler(15f, 0f, 0f)), Is.True);
            Assert.That(rig.LeftAnkle.position, Is.EqualTo(ankle));
            Assert.That(solver.ChainJoints[0].rotation, Is.EqualTo(hip));
        }

        [Test]
        public void GroundedSolve_WithSpeedLimitsStartsFromTheIncomingPose()
        {
            using var rig = new Rig(solverType: typeof(FABRIKSolver));
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            foreach (Transform joint in solver.ChainJoints)
            {
                var limit = joint.gameObject.AddComponent<BallSocketIKJoint>();
                limit.swingPitchHalfAngle = 180f;
                limit.swingYawHalfAngle = 180f;
                limit.limitSpeed = true;
                limit.maxAngularSpeed = 5f;
            }
            rig.Grounder.Initialize();
            solver.Target.position += Vector3.forward * 0.2f;
            solver.SolveWithEndRotation(Quaternion.identity, rig.LeftAnkle.rotation);
            Assert.That(solver.Apply(0f).AnyJointLimited, Is.True);

            // A target already inside tolerance needs no correction to the incoming pose.
            solver.Target.position = rig.LeftAnkle.position;
            solver.Tolerance = 1f;
            solver.SolveWithEndRotation(Quaternion.identity, rig.LeftAnkle.rotation);
            Assert.That(solver.LastSolution.IterationsUsed, Is.Zero);
            for (int i = 0; i < solver.ChainJoints.Count; i++)
            {
                float distance = Vector3.Distance(solver.LastSolution.WorldPositions[i], solver.ChainJoints[i].position);
                Assert.That(distance, Is.LessThan(0.0001f));
            }
        }

        [Test]
        public void ApplicationStatus_ReportsTheGroundersFootOrientation()
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.Grounder.Legs[0].solver;
            solver.Target.rotation = Quaternion.Euler(0f, 30f, 0f);
            rig.AddGround(0.1f, 0f, leftSlope: 15f);
            rig.Grounder.Step(DeltaTime);
            Assert.That(solver.ApplicationStatus.OrientationError, Is.LessThan(0.1f));
        }

        [Test]
        public void InvalidTargetHierarchy_DoesNotMoveTheRig()
        {
            using var rig = new Rig();
            rig.Grounder.Legs[0].solver.Target = rig.LeftKnee;
            Vector3 knee = rig.LeftKnee.position;
            Assert.That(rig.Grounder.Initialize(), Is.False);
            LogAssert.Expect(LogType.Error, "[OpenIK] Leg Grounder disabled: Leg 1's Target must be separate from its joint hierarchy.");
            rig.Grounder.Step(DeltaTime);
            Assert.That(rig.LeftKnee.position, Is.EqualTo(knee));
        }

        [Test]
        public void MissingTargetAfterInitialization_LeavesTheLegOut()
        {
            using var rig = new Rig();
            rig.AddGround(-0.1f, 0f);
            Assert.That(rig.Grounder.Initialize(), Is.True);
            rig.Grounder.Legs[0].solver.Target = null;
            rig.Animate();
            Assert.That(rig.Grounder.HipsOffset, Is.Zero, "The hips must not come down for a leg that stays where it is.");
        }

        [TestCase(0f)]
        [TestCase(0.5f)]
        [TestCase(1f)]
        public void FootLock_CorrectsTheRequestedShareOfSlip(float strength)
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.FootLockStrength = strength;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            for (int i = 0; i < 10; i++)
            {
                rig.Grounder.Root.position += Vector3.forward * 0.003f;
                rig.Animate();
            }
            float expected = start + 0.03f * (1f - strength);
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(expected).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_FollowsTheSupportAsItMoves()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            rig.Grounder.FootLockStrength = 1f;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            rig.Translate(Vector3.forward * 0.04f);
            rig.Grounder.Root.position -= Vector3.forward * 0.005f;
            rig.Animate();
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.04f).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_PlatformCarriesTheToeWhenTheCharacterStaysStill()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            rig.Grounder.FootLockStrength = 1f;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            Vector3 travel = Vector3.forward * 0.03f;
            rig.Translate(travel);
            rig.Grounder.Root.position -= travel;
            rig.Animate();
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + travel.z).Within(PositionEpsilon));
        }

        [TestCase(20)]
        [TestCase(60)]
        [TestCase(120)]
        public void FootLock_ReleaseEasesOnlyTheRemainingCorrection(int framesPerSecond)
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            rig.Grounder.FootLockStrength = 1f;
            const float duration = 0.1f;
            rig.Grounder.FootLockReleaseTime = duration;
            float dt = 1f / framesPerSecond;
            int half = Mathf.RoundToInt(duration * framesPerSecond / 2f);
            PlantBothFeet(rig);
            rig.Animate();
            float start = rig.LeftToes.position.z;
            for (int i = 0; i < 5; i++)
            {
                rig.Grounder.Root.position += Vector3.forward * 0.004f;
                rig.Animate();
            }
            rig.Grounder.Legs[0].ContactOverride = 0f;
            rig.Grounder.Root.position += Vector3.forward * 0.02f;
            for (int i = 0; i < half; i++)
            {
                rig.RestorePose();
                rig.Grounder.Step(dt);
            }
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.03f).Within(PositionEpsilon));
            rig.RestorePose();
            rig.Grounder.Step(0f);
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.03f).Within(PositionEpsilon));
            for (int i = 0; i < half; i++)
            {
                rig.RestorePose();
                rig.Grounder.Step(dt);
            }
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.04f).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_ZeroReleaseTimeLetsTheFootSwingImmediately()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.FootLockStrength = 1f;
            rig.Grounder.FootLockReleaseTime = 0f;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            rig.Grounder.Root.position += Vector3.forward * 0.02f;
            rig.Animate();
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start).Within(PositionEpsilon));
            rig.Grounder.Legs[0].Release = 1f;
            rig.Animate();
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.02f).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_ResetClearsTheOldAnchor()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.FootLockStrength = 1f;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            rig.Grounder.Root.position += Vector3.forward * 0.04f;
            rig.Grounder.ResetState();
            rig.Animate();
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.04f).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_LostSupportReleasesEvenAtFullContact()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.FootLockStrength = 1f;
            rig.Grounder.FootLockReleaseTime = 2f * DeltaTime;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            rig.Grounder.Root.position += Vector3.forward * 0.03f;
            rig.Animate();
            rig.Grounder.GroundLayers = 0;
            rig.Animate();
            rig.Animate();
            rig.Animate();
            Assert.That(rig.Grounder.Legs[0].HasSupport, Is.False);
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.03f).Within(PositionEpsilon));
        }

        [Test]
        public void FootLock_SkimmingFootDoesNotStickToFlatGround()
        {
            using var rig = new Rig(true);
            rig.AddGround(0f, 0f);
            rig.Grounder.FootLockStrength = 1f;
            rig.Animate();
            float start = rig.LeftToes.position.z;
            for (int i = 0; i < 6; i++)
            {
                rig.Grounder.Root.position += Vector3.forward * 0.04f;
                rig.Animate();
            }
            Assert.That(rig.LeftToes.position.z, Is.EqualTo(start + 0.24f).Within(PositionEpsilon));
        }

        [Test]
        public void HipsMotion_SoftensAnAnimatedDipAndResetsAfterTeleport()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.HipsMotionSmoothTime = 0.08f;
            rig.Animate();
            float start = rig.Grounder.Hips.position.y;
            rig.RestorePose();
            rig.Grounder.Hips.position -= Vector3.up * 0.045f;
            rig.Grounder.Step(DeltaTime);
            Assert.That(rig.Grounder.Hips.position.y, Is.InRange(start - 0.02f, start));
            rig.RestorePose();
            rig.Grounder.ResetState();
            rig.Grounder.Hips.position -= Vector3.up * 0.045f;
            rig.Grounder.Step(DeltaTime);
            Assert.That(rig.Grounder.HipsOffset, Is.EqualTo(0f).Within(PositionEpsilon));
        }

        [Test]
        public void HipsMotion_PlantedLegLimitsTheHeightEvenDuringSmoothing()
        {
            using var rig = new Rig();
            rig.AddGround(0f, 0f);
            PlantBothFeet(rig);
            rig.Grounder.HipsMotionSmoothTime = 0.1f;
            rig.Grounder.HipsSmoothTime = 0.3f;
            rig.Animate();
            rig.Grounder.Root.position += Vector3.up * 0.12f;
            rig.Animate();
            Assert.That(rig.LeftAnkle.position.y, Is.EqualTo(Rig.AnkleHeight).Within(PositionEpsilon));
            Assert.That(LegExtension(rig, 0), Is.LessThanOrEqualTo(MaxLegExtension(rig) + PositionEpsilon));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void SteadyStateStep_DoesNotAllocate(bool smoothMotion)
        {
            using var rig = new Rig();
            if (smoothMotion)
            {
                rig.Grounder.FootLockStrength = 1f;
                rig.Grounder.HipsMotionSmoothTime = 0.06f;
            }
            rig.AddGround(0f, 0f);
            for (int i = 0; i < 20; i++)
            {
                rig.Animate();
            }
            TestDelegate steps = () =>
            {
                for (int i = 0; i < 100; i++)
                {
                    rig.Animate();
                }
            };
            Assert.That(steps, Is.Not.AllocatingGCMemory());
        }

        // A character with hips and two nearly straight legs, standing on a plane through its root.
        // Its optional toes hinge 5 centimeters above the sole, 12 centimeters ahead of the ankle.
        private sealed class Rig : IDisposable
        {
            public const float AnkleHeight = 0.1f;
            private readonly List<GameObject> _objects = new();
            private readonly bool _withToes;
            private readonly Type _solverType;
            private readonly List<(Transform bone, Vector3 position, Quaternion rotation)> _pose = new();

            public Rig(bool withToes = false, Type solverType = null)
            {
                _withToes = withToes;
                _solverType = solverType ?? typeof(TwoBoneIKSolver);
                var character = new GameObject("Character");
                _objects.Add(character);
                character.transform.position = Origin;
                Transform hips = new GameObject("Hips").transform;
                hips.SetParent(character.transform, false);
                hips.localPosition = new Vector3(0f, 0.95f, 0f);

                Grounder = character.AddComponent<LegGrounder>();
                Grounder.Root = character.transform;
                Grounder.Hips = hips;
                Grounder.FootSmoothTime = 0f;
                Grounder.HipsSmoothTime = 0f;
                LeftAnkle = AddLeg(character, hips, -0.12f, out Transform leftKnee, out Transform leftToes);
                LeftKnee = leftKnee;
                LeftToes = leftToes;
                RightAnkle = AddLeg(character, hips, 0.12f, out _, out _);
                foreach (Transform bone in hips.GetComponentsInChildren<Transform>())
                    _pose.Add((bone, bone.localPosition, bone.localRotation));
            }

            // Puts the character back in its setup pose, as an Animator writes a pose each frame, and
            // steps the grounder.
            public void Animate()
            {
                RestorePose();
                Grounder.Step(DeltaTime);
            }

            // Puts the character back in its setup pose without stepping the grounder.
            public void RestorePose()
            {
                foreach ((Transform bone, Vector3 position, Quaternion rotation) in _pose)
                    bone.SetLocalPositionAndRotation(position, rotation);
            }

            // Moves the character and everything it stands on, as a character walking over ground of the
            // same shape.
            public void Translate(Vector3 delta)
            {
                foreach (GameObject go in _objects)
                {
                    go.transform.position += delta;
                }
                Physics.SyncTransforms();
            }

            public LegGrounder Grounder { get; }
            public Transform LeftAnkle { get; }
            public Transform LeftKnee { get; }
            public Transform RightAnkle { get; }
            public Transform LeftToes { get; }

            // Adds a box whose top is at the given height under each foot. A slope tilts that foot's
            // box about the sideways axis, toes up.
            public void AddGround(float leftHeight, float rightHeight, float leftSlope = 0f, float rightSlope = 0f)
            {
                AddBox(new Vector3(-0.12f, leftHeight, 0f), leftSlope);
                AddBox(new Vector3(0.12f, rightHeight, 0f), rightSlope);
                Physics.SyncTransforms();
            }

            // Adds a step under the left foot: ground at lowHeight behind edgeZ and at highHeight ahead of
            // it, measured along the foot from the ankle. The right foot stands on ground at rightHeight.
            public void AddStepUnderLeft(float edgeZ, float lowHeight, float highHeight, float rightHeight)
            {
                AddBox(new Vector3(-0.12f, lowHeight, edgeZ - 0.5f), 0f);
                AddBox(new Vector3(-0.12f, highHeight, edgeZ + 0.5f), 0f);
                AddBox(new Vector3(0.12f, rightHeight, 0f), 0f);
                Physics.SyncTransforms();
            }

            public Transform AddSupport(Vector3 top, Vector3 size)
            {
                return AddSupport(top, size, Quaternion.identity);
            }

            // Adds a box with the given rotation whose top face is centered on top.
            public Transform AddSupport(Vector3 top, Vector3 size, Quaternion rotation)
            {
                var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                _objects.Add(box);
                box.transform.localScale = size;
                box.transform.rotation = rotation;
                box.transform.position = Origin + top - box.transform.up * size.y * 0.5f;
                Physics.SyncTransforms();
                return box.transform;
            }

            private void AddBox(Vector3 top, float slope)
            {
                var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                _objects.Add(box);
                box.transform.localScale = new Vector3(0.2f, 1f, 1f);
                box.transform.rotation = Quaternion.Euler(-slope, 0f, 0f);
                box.transform.position = Origin + top - box.transform.up * 0.5f;
            }

            private Transform AddLeg(GameObject character, Transform hips, float side, out Transform knee, out Transform toes)
            {
                Transform hip = new GameObject("Hip").transform;
                hip.SetParent(hips, false);
                hip.localPosition = new Vector3(side, 0f, 0f);
                knee = new GameObject("Knee").transform;
                knee.SetParent(hip, false);
                knee.localPosition = new Vector3(0f, -0.42f, 0.03f);
                Transform ankle = new GameObject("Ankle").transform;
                ankle.SetParent(knee, false);
                ankle.localPosition = new Vector3(0f, -0.43f, -0.03f);
                toes = null;
                if (_withToes)
                {
                    toes = new GameObject("Toes").transform;
                    toes.SetParent(ankle, false);
                    toes.localPosition = new Vector3(0f, -0.05f, 0.12f);
                }

                var holder = new GameObject("Leg IK");
                _objects.Add(holder);
                Transform target = new GameObject("Target").transform;
                target.SetParent(holder.transform, false);
                target.position = ankle.position;
                var solver = holder.AddComponent(_solverType) as SingleChainSolverBase;
                solver.Target = target;
                var twoBone = solver as TwoBoneIKSolver;
                if (twoBone != null)
                {
                    twoBone.EndRotation = TwoBoneEndRotation.MatchTarget;
                }
                SetJoints(solver, hip, knee, ankle);
                Grounder.AddLeg(solver, toes);
                return ankle;
            }

            public static void SetJoints(SingleChainSolverBase solver, params Transform[] joints)
            {
                typeof(SingleChainSolverBase).GetField("chainJoints", BindingFlags.Instance | BindingFlags.NonPublic)
                    .SetValue(solver, new List<Transform>(joints));
            }

            public void Dispose()
            {
                foreach (GameObject go in _objects)
                    Object.DestroyImmediate(go);
            }
        }
    }
}
