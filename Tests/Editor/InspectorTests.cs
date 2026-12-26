using System;
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.UIElements;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    // Builds every OpenIK Inspector in a window and checks that none of them logs an error.
    public sealed class InspectorTests
    {
        private GameObject _rig;
        private Transform[] _joints;
        private Transform _target;
        private Transform _pole;

        [SetUp]
        public void SetUp()
        {
            _rig = new GameObject("Inspector rig");
            _joints = new Transform[4];
            Transform parent = _rig.transform;
            for (int i = 0; i < _joints.Length; i++)
            {
                _joints[i] = new GameObject($"Joint {i}").transform;
                _joints[i].SetParent(parent, false);
                _joints[i].localPosition = Vector3.up;
                parent = _joints[i];
            }
            _target = new GameObject("Target").transform;
            _target.SetParent(_rig.transform, false);
            _pole = new GameObject("Pole").transform;
            _pole.SetParent(_rig.transform, false);
            _pole.localPosition = Vector3.forward;
        }

        [TearDown]
        public void TearDown()
        {
            Object.DestroyImmediate(_rig);
        }

        [UnityTest]
        public IEnumerator SingleChainSolverInspectorsBuild(
            [Values(typeof(FABRIKSolver), typeof(CCDIKSolver), typeof(JacobianIKSolver), typeof(TwoBoneIKSolver))] Type solverType)
        {
            var solver = (SingleChainSolverBase)_rig.AddComponent(solverType);
            int count = _joints.Length;
            bool twoBone = solver as TwoBoneIKSolver != null;
            if (twoBone)
            {
                count = 3;
            }
            using (var serialized = new SerializedObject(solver))
            {
                SerializedProperty joints = serialized.FindProperty("chainJoints");
                joints.arraySize = count;
                for (int i = 0; i < count; i++)
                {
                    joints.GetArrayElementAtIndex(i).objectReferenceValue = _joints[i];
                }
                serialized.FindProperty("target").objectReferenceValue = _target;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            solver.AddPole(_joints[1], _pole);
            yield return InspectorRenderer.Render(solver);
        }

        [UnityTest]
        public IEnumerator TwoBoneInspectorBuildsWithoutJointsOrPole()
        {
            var solver = _rig.AddComponent<TwoBoneIKSolver>();
            yield return InspectorRenderer.Render(solver);
        }

        [UnityTest]
        public IEnumerator AimSolverInspectorBuilds()
        {
            var aim = _rig.AddComponent<AimIKSolver>();
            aim.Target = _target;
            aim.AimTransform = _joints[3];
            aim.SetChain(new[] { _joints[0], _joints[1] });
            yield return InspectorRenderer.Render(aim);
        }

        [UnityTest]
        public IEnumerator NewAimJoints_StartWithTheirDefaults()
        {
            var aim = _rig.AddComponent<AimIKSolver>();
            yield return InspectorRenderer.Render(aim, PressAdd);
            Assert.That(aim.Joints.Count, Is.EqualTo(1));
            yield return InspectorRenderer.Render(aim, inspector => SetSize(inspector, 3));
            Assert.That(aim.Joints.Count, Is.EqualTo(3));
            foreach (AimIKSolver.AimJoint joint in aim.Joints)
            {
                Assert.That(joint.weight, Is.EqualTo(1f));
            }
            Undo.PerformUndo();
        }

        [UnityTest]
        public IEnumerator ResizingTheJointsOfSeveralSolvers_KeepsTheirJoints()
        {
            var shorter = _rig.AddComponent<AimIKSolver>();
            shorter.SetChain(new[] { _joints[0] });
            var longer = _target.gameObject.AddComponent<AimIKSolver>();
            longer.SetChain(new[] { _joints[0], _joints[1], _joints[2] });
            yield return InspectorRenderer.Render(new Object[] { shorter, longer }, inspector => SetSize(inspector, 4));
            Assert.That(longer.Joints.Count, Is.EqualTo(4));
            for (int i = 0; i < 3; i++)
            {
                Assert.That(longer.Joints[i].transform, Is.EqualTo(_joints[i]));
            }
            Undo.PerformUndo();
        }

        [UnityTest]
        public IEnumerator NewLegs_StartWithTheirDefaultsAndTheSoleSizeOfTheLegAbove()
        {
            var grounder = _rig.AddComponent<LegGrounder>();
            yield return InspectorRenderer.Render(grounder, PressAdd);
            Assert.That(grounder.Legs.Count, Is.EqualTo(1));
            var defaults = new LegGrounder.Leg();
            LegGrounder.Leg first = grounder.Legs[0];
            Assert.That(first.ankleHeight, Is.EqualTo(defaults.ankleHeight));
            Assert.That(first.toeLength, Is.EqualTo(defaults.toeLength));
            Assert.That(first.width, Is.EqualTo(defaults.width));

            first.solver = _rig.AddComponent<TwoBoneIKSolver>();
            first.ankleHeight = 0.3f;
            first.toeLength = 0.4f;
            first.IsCalibrated = true;
            yield return InspectorRenderer.Render(grounder, PressAdd);
            Assert.That(grounder.Legs.Count, Is.EqualTo(2));
            LegGrounder.Leg second = grounder.Legs[1];
            Assert.That(second.toeLength, Is.EqualTo(0.4f));
            Assert.That(second.ankleHeight, Is.EqualTo(defaults.ankleHeight));
            Assert.That(second.solver == null, Is.True);
            Assert.That(second.IsCalibrated, Is.False);
        }

        [UnityTest]
        public IEnumerator AimSolverInspector_NamesTheMissingSetup()
        {
            var aim = _rig.AddComponent<AimIKSolver>();
            var notes = new List<string>[3];
            yield return InspectorRenderer.Render(aim, inspector => notes[0] = InspectorRenderer.VisibleNotes(inspector));
            aim.AimTransform = _joints[3];
            aim.SetChain(new[] { _joints[0], _joints[1] });
            yield return InspectorRenderer.Render(aim, inspector => notes[1] = InspectorRenderer.VisibleNotes(inspector));
            aim.Target = _target;
            yield return InspectorRenderer.Render(aim, inspector => notes[2] = InspectorRenderer.VisibleNotes(inspector));
            Assert.That(notes[0], Is.EqualTo(new[] { "Assign the Aim Transform." }));
            Assert.That(notes[1], Is.EqualTo(new[] { "Without a Target, this solver does nothing." }));
            Assert.That(notes[2], Is.Empty);
        }

        private static void PressAdd(VisualElement inspector)
        {
            var list = inspector.Q<ListView>();
            InspectorRenderer.Press(list.Q<Button>(name: "unity-list-view__add-button"));
        }

        private static void SetSize(VisualElement inspector, int size)
        {
            var list = inspector.Q<ListView>();
            list.Q<TextField>(name: "unity-list-view__size-field").value = size.ToString();
        }

        [UnityTest]
        public IEnumerator JointInspectorsBuild(
            [Values(typeof(HingeIKJoint), typeof(BallSocketIKJoint), typeof(SliderIKJoint))] Type jointType)
        {
            Component joint = _joints[1].gameObject.AddComponent(jointType);
            yield return InspectorRenderer.Render(joint);
        }

        [UnityTest]
        public IEnumerator LegGrounderInspectorBuilds()
        {
            var grounder = _rig.AddComponent<LegGrounder>();
            yield return InspectorRenderer.Render(grounder);
            var solver = _rig.AddComponent<TwoBoneIKSolver>();
            solver.Target = _target;
            using (var serialized = new SerializedObject(solver))
            {
                SerializedProperty joints = serialized.FindProperty("chainJoints");
                joints.arraySize = 3;
                for (int i = 0; i < 3; i++)
                {
                    joints.GetArrayElementAtIndex(i).objectReferenceValue = _joints[i];
                }
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            grounder.AddLeg(solver);
            yield return InspectorRenderer.Render(grounder);
        }

        [UnityTest]
        public IEnumerator ReferencePoseInspectorBuilds()
        {
            var pose = _rig.AddComponent<IKReferencePose>();
            yield return InspectorRenderer.Render(pose);
            pose.Capture();
            var solver = _rig.AddComponent<FABRIKSolver>();
            solver.ReferencePose = pose;
            yield return InspectorRenderer.Render(pose);
        }
    }
}
