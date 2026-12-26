using System;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    public class SolverWeightTests
    {
        [TestCase(typeof(FABRIKSolver))]
        [TestCase(typeof(CCDIKSolver))]
        [TestCase(typeof(JacobianIKSolver))]
        [TestCase(typeof(TwoBoneIKSolver))]
        [TestCase(typeof(MultiFABRIKSolver))]
        [TestCase(typeof(AimIKSolver))]
        public void Weight_BlendsParentRelativeRotationsAndPreservesLengths(Type type)
        {
            using var rig = new Rig(type);
            Assert.That(rig.Solver.Weight, Is.EqualTo(1f));
            Assert.That(rig.Solver.Solve(), Is.True);
            SolverJoint[] joints = rig.Solver.Chain.Joints;
            Pose[] incoming = ReadLocalPoses(joints);
            IKSolverOutput output = rig.Solver.LastSolution;
            var expected = new Quaternion[joints.Length];
            for (int i = 0; i < joints.Length; i++)
            {
                int parent = joints[i].ParentIndex;
                Quaternion parentRotation = parent >= 0 ? output.WorldRotations[parent] : rig.Root.transform.rotation;
                expected[i] = Quaternion.Inverse(parentRotation) * output.WorldRotations[i];
            }
            float error = output.FinalError;
            foreach (float weight in new[] { 0f, 0.25f, 0.5f, 1f })
            {
                Restore(joints, incoming);
                rig.Solver.Weight = weight;
                rig.Solver.SnapToSolution();
                for (int i = 0; i < joints.Length; i++)
                {
                    Quaternion rotation = incoming[i].rotation;
                    if (output.WritesRotation[i])
                    {
                        rotation = Quaternion.Slerp(rotation, expected[i], weight);
                    }
                    AssertRotation(joints[i].Transform.localRotation, rotation);
                    Assert.That(Vector3.Distance(joints[i].Transform.localPosition, incoming[i].position), Is.LessThan(0.0001f));
                }
                Assert.That(output.FinalError, Is.EqualTo(error), "Application must not change the numerical solution.");
                Assert.That(rig.Solver.ApplicationStatus.Weight, Is.EqualTo(weight));
                Assert.That(rig.Solver.ApplicationStatus.ReachedSolution, Is.EqualTo(weight == 1f));
            }
        }

        [TestCase(typeof(FABRIKSolver))]
        [TestCase(typeof(CCDIKSolver))]
        [TestCase(typeof(JacobianIKSolver))]
        [TestCase(typeof(TwoBoneIKSolver))]
        [TestCase(typeof(MultiFABRIKSolver))]
        [TestCase(typeof(AimIKSolver))]
        public void FreshAnimationPose_DoesNotAccumulateWeight(Type type)
        {
            using var rig = new Rig(type);
            rig.Solver.Solve();
            SolverJoint[] joints = rig.Solver.Chain.Joints;
            Pose[] animation = ReadLocalPoses(joints);
            rig.Solver.Weight = 0.3f;
            rig.Solver.Step(1f / 60f);
            Pose[] first = ReadLocalPoses(joints);
            for (int frame = 0; frame < 20; frame++)
            {
                Restore(joints, animation);
                rig.Solver.Step(1f / 60f);
                for (int i = 0; i < joints.Length; i++)
                {
                    AssertRotation(joints[i].Transform.localRotation, first[i].rotation);
                }
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void PartialWeight_DoesNotAllocate(bool speedLimited)
        {
            using var rig = new Rig(typeof(CCDIKSolver));
            if (speedLimited)
            {
                var hinge = rig.Joints[0].gameObject.AddComponent<HingeIKJoint>();
                hinge.hingeAxis = Vector3.forward;
                hinge.limitSpeed = true;
                hinge.maxAngularSpeed = 30f;
            }
            rig.Solver.Weight = 0.4f;
            rig.Solver.Step(0.1f);
            rig.Solver.Step(0.1f);
            Assert.That(() => rig.Solver.Step(0.1f), UnityEngine.TestTools.Constraints.ConstraintExtensions.AllocatingGCMemory(Is.Not));
        }

        [Test]
        public void ZeroWeight_ResetsBeforeAnimation_ButDoesNotRestoreCachedInterpolation()
        {
            using var rig = new Rig(typeof(CCDIKSolver));
            var initial = new Quaternion[rig.Joints.Count];
            for (int i = 0; i < rig.Joints.Count; i++)
            {
                initial[i] = rig.Joints[i].localRotation;
            }
            rig.Solver.UpdateMode = UpdateMode.FixedUpdate;
            rig.Solver.ResetBeforeAnimation = true;
            Invoke(rig.Solver, "FixedUpdate");
            Invoke(rig.Solver, "LateUpdate");
            Assert.That(Quaternion.Angle(rig.Joints[0].localRotation, initial[0]), Is.GreaterThan(1f));

            // A joint the Animator does not write must not keep the IK result at zero weight.
            rig.Solver.Weight = 0f;
            Invoke(rig.Solver, "Update");
            for (int i = 0; i < rig.Joints.Count; i++)
            {
                AssertRotation(rig.Joints[i].localRotation, initial[i]);
            }

            // The Animator writes this frame's pose. Nothing else writes at zero weight.
            rig.Joints[0].localRotation = Quaternion.Euler(15f, 20f, 35f);
            Pose[] incoming = ReadLocalPoses(rig.Solver.Chain.Joints);
            foreach (Transform joint in rig.Joints)
            {
                joint.hasChanged = false;
            }
            Invoke(rig.Solver, "FixedUpdate");
            Invoke(rig.Solver, "LateUpdate");
            rig.Solver.Step(1f);
            rig.Solver.Solve();
            rig.Solver.Apply(1f);
            Assert.That(rig.Solver.SnapToSolution(), Is.False);
            for (int i = 0; i < rig.Joints.Count; i++)
            {
                AssertRotation(rig.Joints[i].localRotation, incoming[i].rotation);
                Assert.That(rig.Joints[i].hasChanged, Is.False);
            }
            Assert.That(rig.Solver.ApplicationStatus.Applied, Is.False);
            rig.Solver.Weight = 0.5f;
            Invoke(rig.Solver, "FixedUpdate");
            Assert.That(rig.Solver.ApplicationStatus.Applied, Is.True);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void Slider_BlendsTravelAfterSpeedLimits(bool limited)
        {
            using var rig = new Rig(typeof(FABRIKSolver));
            var slider = rig.Joints[1].gameObject.AddComponent<SliderIKJoint>();
            slider.slideAxis = Vector3.up;
            slider.minLength = 0f;
            slider.maxLength = 4f;
            slider.limitSpeed = limited;
            slider.maxLinearSpeed = 1f;
            var solver = (FABRIKSolver)rig.Solver;
            solver.Target.position = rig.Root.transform.TransformPoint(new Vector3(0f, 4f, 0f));
            solver.Solve();
            SolverJoint[] joints = solver.Chain.Joints;
            Pose[] incoming = ReadLocalPoses(joints);
            solver.Apply(0.2f);
            Vector3 full = rig.Joints[1].localPosition;
            Assert.That(Vector3.Distance(full, incoming[1].position), Is.GreaterThan(0.05f));
            Restore(joints, incoming);
            solver.Weight = 0.5f;
            solver.Apply(0.2f);
            Vector3 expected = Vector3.Lerp(incoming[1].position, full, 0.5f);
            Assert.That(Vector3.Distance(rig.Joints[1].localPosition, expected), Is.LessThan(0.0001f));
            Assert.That(solver.ApplicationStatus.UsedSpeedLimits, Is.EqualTo(limited));
            if (limited)
            {
                Assert.That(Vector3.Distance(rig.Joints[1].localPosition, incoming[1].position), Is.EqualTo(0.1f).Within(0.0001f));
                Restore(joints, incoming);
                solver.Apply(0f);
                Assert.That(Vector3.Distance(rig.Joints[1].localPosition, incoming[1].position), Is.LessThan(0.0001f));
            }
        }

        [Test]
        public void BranchingSolver_BlendsFloatingRootPosition()
        {
            using var rig = new Rig(typeof(MultiFABRIKSolver));
            var solver = (MultiFABRIKSolver)rig.Solver;
            solver.RootPin = 0f;
            Vector3 incoming = rig.Joints[0].position;
            solver.Solve();
            Vector3 solved = solver.LastSolution.WorldPositions[0];
            Assert.That(Vector3.Distance(incoming, solved), Is.GreaterThan(0.01f));
            solver.Weight = 0.4f;
            solver.SnapToSolution();
            Assert.That(Vector3.Distance(rig.Joints[0].position, Vector3.Lerp(incoming, solved, 0.4f)), Is.LessThan(0.0001f));
        }

        [Test]
        public void Weight_PreservesAimSerializedPathAndCanBeAnimated()
        {
            using var rig = new Rig(typeof(AimIKSolver));
            JsonUtility.FromJsonOverwrite("{\"weight\":0.35}", rig.Solver);
            var serialized = new SerializedObject(rig.Solver);
            Assert.That(serialized.FindProperty("weight").floatValue, Is.EqualTo(0.35f));
            Assert.That(rig.Solver.Weight, Is.EqualTo(0.35f));
            var clip = new AnimationClip();
            try
            {
                clip.SetCurve("", typeof(AimIKSolver), "weight", AnimationCurve.Linear(0f, 0f, 1f, 1f));
                clip.SampleAnimation(rig.Root, 0.75f);
                Assert.That(rig.Solver.Weight, Is.EqualTo(0.75f).Within(0.0001f));
            }
            finally
            {
                Object.DestroyImmediate(clip);
            }
        }

        [TestCase(-1f, 0f)]
        [TestCase(2f, 1f)]
        [TestCase(float.NaN, 0f)]
        public void Weight_ClampsScriptAndSerializedValues(float value, float expected)
        {
            using var rig = new Rig(typeof(FABRIKSolver));
            rig.Solver.Weight = value;
            Assert.That(rig.Solver.Weight, Is.EqualTo(expected));
            var serialized = new SerializedObject(rig.Solver);
            serialized.FindProperty("weight").floatValue = value;
            serialized.ApplyModifiedPropertiesWithoutUndo();
            Assert.That(rig.Solver.Weight, Is.EqualTo(expected));
        }

        private static void Invoke(OpenIKSolverBase solver, string method)
        {
            typeof(OpenIKSolverBase).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic).Invoke(solver, null);
        }

        private static Pose[] ReadLocalPoses(SolverJoint[] joints)
        {
            var poses = new Pose[joints.Length];
            for (int i = 0; i < joints.Length; i++)
            {
                joints[i].Transform.GetLocalPositionAndRotation(out poses[i].position, out poses[i].rotation);
            }
            return poses;
        }

        private static void Restore(SolverJoint[] joints, Pose[] poses)
        {
            for (int i = 0; i < joints.Length; i++)
            {
                joints[i].Transform.SetLocalPositionAndRotation(poses[i].position, poses[i].rotation);
            }
        }

        private static void AssertRotation(Quaternion actual, Quaternion expected)
        {
            Assert.That(Quaternion.Angle(actual, expected), Is.LessThan(0.06f));
        }

        private sealed class Rig : IDisposable
        {
            public readonly GameObject Root = new("Weighted rig");
            public readonly List<Transform> Joints = new();
            public readonly OpenIKSolverBase Solver;

            public Rig(Type type)
            {
                Root.SetActive(false);
                Root.transform.SetPositionAndRotation(new Vector3(2f, -1f, 3f), Quaternion.Euler(10f, 20f, 30f));
                Transform parent = Root.transform;
                for (int i = 0; i < 3; i++)
                {
                    var joint = new GameObject("Joint " + i).transform;
                    joint.SetParent(parent, false);
                    joint.localPosition = i == 0 ? Vector3.zero : Vector3.up;
                    Joints.Add(joint);
                    parent = joint;
                }
                var target = new GameObject("Target").transform;
                target.SetParent(Root.transform, false);
                target.localPosition = new Vector3(1.2f, 1.4f, 0.4f);
                Solver = (OpenIKSolverBase)Root.AddComponent(type);
                Solver.UpdateMode = UpdateMode.Manual;
                Solver.MaxIterations = 30;
                var single = Solver as SingleChainSolverBase;
                var aim = Solver as AimIKSolver;
                var multi = Solver as MultiFABRIKSolver;
                if (single != null)
                {
                    single.Target = target;
                    typeof(SingleChainSolverBase).GetField("chainJoints", BindingFlags.Instance | BindingFlags.NonPublic).SetValue(single, Joints);
                }
                else if (aim != null)
                {
                    aim.Target = target;
                    aim.AimTransform = Joints[2];
                    aim.AimAxis = Vector3.up;
                    aim.SetChain(Joints);
                }
                else if (multi != null)
                {
                    multi.AddChain("Arm", Joints, target);
                    var branch = new GameObject("Branch").transform;
                    branch.SetParent(Joints[0], false);
                    branch.localPosition = Vector3.left;
                    multi.AddChain("Branch", new[] { Joints[0], branch }, target);
                    Joints.Add(branch);
                }
            }

            public void Dispose()
            {
                Object.DestroyImmediate(Root);
            }
        }
    }
}
