using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    // Setting up solvers from a script. Unity calls Awake inside AddComponent and Instantiate in Play mode,
    // before a script can assign anything. Edit mode does not, so these tests call it.
    public class SolverSetupTests
    {
        private const float PositionEpsilon = 0.01f;
        private const float AngleEpsilon = 0.1f;

        private static readonly Type[] SingleChainSolvers =
        {
            typeof(FABRIKSolver), typeof(CCDIKSolver), typeof(JacobianIKSolver), typeof(TwoBoneIKSolver)
        };

        [Test]
        public void ComponentAddedByScript_CanBeSetUpAfterAwake([ValueSource(nameof(SingleChainSolvers))] Type type)
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.AddSolver(type);
            Awake(solver);
            Assert.That(solver.enabled, Is.True);

            solver.SetChain(rig.Joints);
            solver.Target = rig.Target;
            solver.Step(1f);

            Assert.That(solver.ChainJoints, Is.EqualTo(rig.Joints));
            Assert.That(Vector3.Distance(rig.End.position, rig.Target.position), Is.LessThan(PositionEpsilon));
            LogAssert.NoUnexpectedReceived();
        }

        // A spawned prefab has its joints, but its target is often an object in the scene.
        [Test]
        public void TargetAssignedAfterAwake_StartsTheSolver([ValueSource(nameof(SingleChainSolvers))] Type type)
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.AddSolver(type);
            solver.SetChain(rig.Joints);
            Awake(solver);
            solver.Target = rig.Target;
            solver.Step(1f);

            Assert.That(Vector3.Distance(rig.End.position, rig.Target.position), Is.LessThan(PositionEpsilon));
            LogAssert.NoUnexpectedReceived();
        }

        [TestCase(true, "at least two chain joints are required.")]
        [TestCase(false, "target is not assigned.")]
        public void SetupThatStaysIncomplete_IsReportedInTheFirstStep(bool hasTarget, string problem)
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.AddSolver(typeof(FABRIKSolver));
            if (hasTarget)
            {
                solver.Target = rig.Target;
            }
            else
            {
                solver.SetChain(rig.Joints);
            }
            Awake(solver);
            LogAssert.NoUnexpectedReceived();

            LogAssert.Expect(LogType.Error, "[OpenIK] FABRIK Solver disabled: " + problem);
            solver.Step(1f);
            Assert.That(solver.enabled, Is.False);
        }

        [Test]
        public void MultiFABRIKAddedByScript_CanBeSetUpAfterAwake()
        {
            using var rig = new Rig();
            var solver = rig.Root.AddComponent<MultiFABRIKSolver>();
            solver.UpdateMode = UpdateMode.Manual;
            solver.MaxIterations = 100;
            Awake(solver);
            Assert.That(solver.enabled, Is.True);

            solver.AddChain("Arm", rig.Joints, rig.Target);
            solver.Step(1f);

            Assert.That(Vector3.Distance(rig.End.position, rig.Target.position), Is.LessThan(PositionEpsilon));
            LogAssert.NoUnexpectedReceived();
        }

        [Test]
        public void SetChainWithoutJoints_Throws()
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.AddSolver(typeof(FABRIKSolver));
            Assert.Throws<ArgumentNullException>(() => solver.SetChain(null));
        }

        // Limits are relative to the pose in which a joint was measured, so measuring a bent chain would shift them.
        [TestCase(false)]
        [TestCase(true)]
        public void SetChainOnARunningSolver_KeepsThePoseAndTheJointLimits(bool usesReferencePose)
        {
            using var rig = new Rig();
            HingeIKJoint hinge = rig.AddHinge(1, 30f);
            Transform tip = rig.AddJoint();
            rig.Joints.Remove(tip);
            SingleChainSolverBase solver = rig.AddRunningSolver(typeof(FABRIKSolver));
            if (usesReferencePose)
            {
                solver.ReferencePose = rig.Root.AddComponent<IKReferencePose>();
                solver.ReferencePose.Capture();
            }
            Quaternion straight = rig.Joints[1].localRotation;
            rig.Target.position = new Vector3(1.5f, 0.2f, 0f);
            solver.Step(1f);
            Assert.That(Quaternion.Angle(straight, rig.Joints[1].localRotation), Is.EqualTo(30f).Within(AngleEpsilon));

            rig.Joints.Add(tip);
            // Close to the root, so the joints bend as far as they can.
            rig.Target.position = new Vector3(0.3f, 0.1f, 0f);
            Vector3[] positions = rig.Joints.Select(joint => joint.position).ToArray();
            for (int i = 0; i < 3; i++)
            {
                solver.SetChain(rig.Joints);
                solver.Solve();
                Assert.That(rig.Joints.Select(joint => joint.position), Is.EqualTo(positions));
                solver.Step(1f);
                Assert.That(Quaternion.Angle(straight, rig.Joints[1].localRotation), Is.EqualTo(30f).Within(AngleEpsilon));
                positions = rig.Joints.Select(joint => joint.position).ToArray();
            }
            Assert.That(hinge.IKParentTransform, Is.SameAs(rig.Joints[0]));
            Assert.That(solver.Chain.Joints[^1].Transform, Is.SameAs(tip));
        }

        [Test]
        public void SetChainOnARunningSolver_KeepsTheSliderLimits()
        {
            using var rig = new Rig();
            var slider = rig.Joints[2].gameObject.AddComponent<SliderIKJoint>();
            slider.slideAxis = Vector3.up;
            slider.minLength = 0f;
            slider.maxLength = 0.5f;
            SingleChainSolverBase solver = rig.AddRunningSolver(typeof(FABRIKSolver));
            rig.Target.position = Vector3.up * 10f;

            for (int i = 0; i < 3; i++)
            {
                solver.Step(1f);
                Assert.That(rig.Joints[2].localPosition.magnitude, Is.EqualTo(1.5f).Within(PositionEpsilon));
                // A script can also pass the joints it reads from the solver.
                solver.SetChain(solver.ChainJoints);
            }
            Assert.That(solver.ChainJoints, Is.EqualTo(rig.Joints));
        }

        [Test]
        public void SetChainAfterAScaleChange_MeasuresTheSegmentsAgain()
        {
            using var rig = new Rig();
            rig.AddHinge(1, 30f);
            SingleChainSolverBase solver = rig.AddRunningSolver(typeof(FABRIKSolver));
            Quaternion straight = rig.Joints[1].localRotation;
            rig.Target.position = new Vector3(0.3f, 0.1f, 0f);
            solver.Step(1f);

            rig.Root.transform.localScale = Vector3.one * 2f;
            solver.SetChain(solver.ChainJoints);
            solver.Step(1f);

            Assert.That(solver.Chain.ChainLength, Is.EqualTo(4f).Within(PositionEpsilon));
            Assert.That(Quaternion.Angle(straight, rig.Joints[1].localRotation), Is.EqualTo(30f).Within(AngleEpsilon));
        }

        [Test]
        public void SetChainAfterAJointIsDestroyed_KeepsTheOtherLimits()
        {
            using var rig = new Rig();
            rig.AddHinge(1, 30f);
            rig.AddJoint();
            SingleChainSolverBase solver = rig.AddRunningSolver(typeof(FABRIKSolver));
            Quaternion straight = rig.Joints[1].localRotation;
            rig.Target.position = new Vector3(1.5f, 0.2f, 0f);
            solver.Step(1f);

            Object.DestroyImmediate(rig.End.gameObject);
            rig.Joints.RemoveAt(rig.Joints.Count - 1);
            solver.SetChain(rig.Joints);
            solver.Step(1f);

            Assert.That(solver.Chain.Count, Is.EqualTo(3));
            Assert.That(Quaternion.Angle(straight, rig.Joints[1].localRotation), Is.LessThan(30f + AngleEpsilon));
            LogAssert.NoUnexpectedReceived();
        }

        [Test]
        public void SetChainWithoutTarget_WaitsOnARunningSolver()
        {
            using var rig = new Rig();
            SingleChainSolverBase solver = rig.AddRunningSolver(typeof(FABRIKSolver));
            solver.Step(1f);
            solver.Target = null;
            rig.AddJoint();
            solver.SetChain(rig.Joints);
            Assert.That(solver.Solve(), Is.False);
            Assert.That(solver.enabled, Is.True);

            solver.Target = rig.Target;
            solver.Step(1f);
            Assert.That(solver.Chain.Count, Is.EqualTo(4));
            Assert.That(Vector3.Distance(rig.End.position, rig.Target.position), Is.LessThan(PositionEpsilon));
            LogAssert.NoUnexpectedReceived();
        }

        // Match Target keeps the offset between the end joint and the target. Measuring again must not change it.
        [Test]
        public void SetChainOnARunningTwoBone_KeepsTheEndRotation()
        {
            using var rig = new Rig();
            rig.End.localRotation = Quaternion.Euler(0f, 20f, 0f);
            var solver = (TwoBoneIKSolver)rig.AddRunningSolver(typeof(TwoBoneIKSolver));
            solver.EndRotation = TwoBoneEndRotation.MatchTarget;
            rig.Target.rotation = Quaternion.Euler(0f, 0f, 60f);
            solver.Step(1f);
            Quaternion rotation = rig.End.rotation;

            solver.SetChain(rig.Joints);
            solver.Step(1f);

            Assert.That(Quaternion.Angle(rotation, rig.End.rotation), Is.LessThan(AngleEpsilon));
        }

        [Test]
        public void JacobianSetUpByScript_CanSolveOnlyForPosition()
        {
            Assert.That(SolveJacobian(JacobianOrientationMode.FullRotation), Is.GreaterThan(0.1f), "The rotation pulls the chain off the target.");
            Assert.That(SolveJacobian(JacobianOrientationMode.None), Is.LessThan(PositionEpsilon));
        }

        // Returns the distance to a target whose rotation the chain cannot match at the target's position.
        private static float SolveJacobian(JacobianOrientationMode mode)
        {
            using var rig = new Rig();
            rig.Target.rotation = Quaternion.Euler(0f, 0f, 170f);
            var solver = (JacobianIKSolver)rig.AddRunningSolver(typeof(JacobianIKSolver));
            solver.OrientationMode = mode;
            solver.Step(1f);
            return solver.ApplicationStatus.PositionError;
        }

        [Test]
        public void JacobianSettings_StayWithinTheirRange()
        {
            using var rig = new Rig();
            var solver = (JacobianIKSolver)rig.AddSolver(typeof(JacobianIKSolver));
            solver.Damping = -1f;
            solver.StepSize = 0f;
            solver.OrientationWeight = 5f;
            Assert.That(solver.Damping, Is.Zero);
            Assert.That(solver.StepSize, Is.EqualTo(0.01f));
            Assert.That(solver.OrientationWeight, Is.EqualTo(3f));
        }

        private static void Awake(OpenIKSolverBase solver)
        {
            typeof(OpenIKSolverBase).GetMethod("Awake", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(solver, null);
        }

        // An upright chain with a slight bend and a target within its reach.
        private sealed class Rig : IDisposable
        {
            public readonly GameObject Root = new("Rig");
            public readonly List<Transform> Joints = new();
            public readonly Transform Target = new GameObject("Target").transform;

            public Rig()
            {
                AddJoint();
                AddJoint();
                AddJoint();
                Joints[1].localRotation = Quaternion.Euler(0f, 0f, 10f);
                Target.position = new Vector3(0.8f, 1.2f, 0f);
            }

            public Transform End => Joints[^1];

            public Transform AddJoint()
            {
                Transform joint = new GameObject("Joint " + Joints.Count).transform;
                bool isFirst = Joints.Count == 0;
                joint.SetParent(isFirst ? Root.transform : End, false);
                joint.localPosition = isFirst ? Vector3.zero : Vector3.up;
                Joints.Add(joint);
                return joint;
            }

            public HingeIKJoint AddHinge(int joint, float limit)
            {
                var hinge = Joints[joint].gameObject.AddComponent<HingeIKJoint>();
                hinge.hingeAxis = Vector3.forward;
                hinge.hingeMinAngle = -limit;
                hinge.hingeMaxAngle = limit;
                return hinge;
            }

            public SingleChainSolverBase AddSolver(Type type)
            {
                var solver = (SingleChainSolverBase)Root.AddComponent(type);
                solver.UpdateMode = UpdateMode.Manual;
                solver.MaxIterations = 100;
                var jacobian = solver as JacobianIKSolver;
                if (jacobian != null)
                {
                    jacobian.OrientationMode = JacobianOrientationMode.None;
                }
                return solver;
            }

            public SingleChainSolverBase AddRunningSolver(Type type)
            {
                var solver = (SingleChainSolverBase)Root.AddComponent(type);
                solver.UpdateMode = UpdateMode.Manual;
                solver.MaxIterations = 100;
                solver.SetChain(Joints);
                solver.Target = Target;
                Assert.That(solver.Solve(), Is.True);
                return solver;
            }

            public void Dispose()
            {
                Object.DestroyImmediate(Target.gameObject);
                Object.DestroyImmediate(Root);
            }
        }
    }
}
