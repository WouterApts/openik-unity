using System;
using System.Collections.Generic;
using System.Reflection;
using System.Text.RegularExpressions;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using UnityEngine.TestTools;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    public class ReferencePoseTests
    {
        [TestCase(true)]
        [TestCase(false)]
        public void LegacyStartingPoseSetting_SurvivesPrefabImportAndResave(bool enabled)
        {
            using var rig = new Rig();
            string path = "Assets/OpenIKReferenceRenameTest_" + Guid.NewGuid().ToString("N") + ".prefab";
            GameObject loaded = null;
            try
            {
                rig.Solver.SolveFromReferencePose = enabled;
                rig.Target.SetParent(rig.Root.transform);
                PrefabUtility.SaveAsPrefabAsset(rig.Root, path);
                string yaml = System.IO.File.ReadAllText(path);
                Assert.That(yaml, Does.Contain("solveFromReferencePose:"));
                System.IO.File.WriteAllText(path, yaml.Replace("solveFromReferencePose:", "solveFromRestPose:"));
                AssetDatabase.ImportAsset(path, ImportAssetOptions.ForceUpdate);
                loaded = PrefabUtility.LoadPrefabContents(path);
                var solver = loaded.GetComponent<CCDIKSolver>();
                Assert.That(solver.SolveFromReferencePose, Is.EqualTo(enabled));
                using (var serialized = new SerializedObject(solver))
                {
                    var setting = serialized.FindProperty("solveFromReferencePose");
                    Assert.That(setting.boolValue, Is.EqualTo(enabled));
                    Assert.That(setting.displayName, Is.EqualTo("Solve From Reference Pose"));
                }
                PrefabUtility.SaveAsPrefabAsset(loaded, path);
                yaml = System.IO.File.ReadAllText(path);
                Assert.That(yaml, Does.Contain("solveFromReferencePose:"));
                Assert.That(yaml, Does.Not.Contain("solveFromRestPose:"));
            }
            finally
            {
                if (loaded != null) PrefabUtility.UnloadPrefabContents(loaded);
                AssetDatabase.DeleteAsset(path);
            }
        }

        [Test]
        public void LegacyAliases_ShareReferenceDataAndPreserveFieldAccess()
        {
            using var rig = new Rig();
#pragma warning disable CS0618 // This test uses the legacy names on purpose.
            rig.Solver.SolveFromRestPose = true;
            Assert.That(rig.Solver.SolveFromReferencePose, Is.True);
            rig.Solver.SolveFromReferencePose = false;
            Assert.That(rig.Solver.SolveFromRestPose, Is.False);

            var joint = new SolverJoint { RestLocalOffset = Vector3.right, RestLocalRotation = Quaternion.identity };
            joint.RestLocalOffset.y = 2;
            ref float length = ref joint.RestLocalOffsetLength;
            length = 3;
            Position(joint.ReferenceLocalOffset, new Vector3(1, 2, 0));
            Assert.That(joint.ReferenceLocalOffsetLength, Is.EqualTo(3));
            joint.ReferenceLocalRotation = Quaternion.Euler(10, 20, 30);
            Rotation(joint.RestLocalRotation, joint.ReferenceLocalRotation);

            var angular = new IAngularConstraint.SetupData(restLocalRotation: joint.ReferenceLocalRotation);
            Rotation(angular.RestLocalRotation, angular.ReferenceLocalRotation);
            var setup = new ISegmentConstraint.SetupData(restLocalOffset: Vector3.right, restLocalOffsetLength: 1,
                parentRotation: Quaternion.identity, childRotation: Quaternion.identity, hasParent: true);
            Position(setup.RestLocalOffset, setup.ReferenceLocalOffset);
            Assert.That(setup.RestLocalOffsetLength, Is.EqualTo(setup.ReferenceLocalOffsetLength));
#pragma warning restore CS0618
        }

        [Test]
        public void ReferenceStart_UsesLegacyCustomSegmentHooks()
        {
            using var rig = new Rig();
            rig.Solver.Solve();
            var segment = new LegacySegmentConstraint();
            rig.Solver.Chain.Joints[1].Segment = segment;
            rig.Solver.Chain.SyncSolverStateFromReferencePose();
            Assert.That(segment.ResetCount, Is.EqualTo(1));
            Position(rig.Solver.Chain.Joints[1].SolverPosition, rig.First.position + Vector3.up);
        }

        [Test]
        public void CaptureAndSolve_DoNotWriteTransforms_AndOnlyConfiguredJointsAreSolved()
        {
            using var rig = new Rig();
            Transform finger = Child(rig.Tip, "Finger", Vector3.forward * .2f);
            var before = rig.Root.GetComponentsInChildren<Transform>(true);
            var json = new string[before.Length];
            for (int i = 0; i < before.Length; i++) json[i] = EditorJsonUtility.ToJson(before[i]);
            rig.Capture();
            rig.Solver.Solve();
            Assert.That(rig.Pose.TransformCount, Is.EqualTo(before.Length));
            Assert.That(rig.Solver.LastSolution.JointCount, Is.EqualTo(3));
            for (int i = 0; i < before.Length; i++) Assert.That(EditorJsonUtility.ToJson(before[i]), Is.EqualTo(json[i]));
            Assert.That(rig.Solver.LastSolution.ChainTransforms, Has.No.Member(finger));
        }

        [Test]
        public void SavedReference_SurvivesDifferentStartupPoseAndRebuild_WhileSolveStartsFromAnimation()
        {
            using var rig = new Rig();
            rig.First.localRotation = Quaternion.Euler(0, 0, 25);
            rig.Capture();
            rig.First.localRotation = Quaternion.Euler(0, 0, 85);
            rig.Solver.Solve();
            Rotation(rig.Solver.Chain.Joints[0].ReferenceLocalRotation, Quaternion.Euler(0, 0, 25));
            Rotation(rig.Solver.LastSolution.WorldRotations[0], rig.First.rotation);
            typeof(OpenIKSolverBase).GetMethod("Rebuild", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(rig.Solver, null);
            Rotation(rig.Solver.Chain.Joints[0].ReferenceLocalRotation, Quaternion.Euler(0, 0, 25));
            rig.Solver.SolveFromReferencePose = true;
            rig.Solver.Solve();
            Rotation(rig.Solver.LastSolution.WorldRotations[0], rig.Root.transform.rotation * Quaternion.Euler(0, 0, 25));
            Rotation(rig.First.localRotation, Quaternion.Euler(0, 0, 85));
        }

        [Test]
        public void WithoutReferencePose_UsesStartupPose()
        {
            using var rig = new Rig();
            rig.First.localRotation = Quaternion.Euler(0, 15, 37);
            Assert.That(rig.Solver.ReferencePose, Is.Null);
            rig.Solver.Solve();
            Rotation(rig.Solver.Chain.Joints[0].ReferenceLocalRotation, rig.First.localRotation);
        }

        [Test]
        public void ScaledRig_UsesCapturedPoseAtCurrentScale()
        {
            using var rig = new Rig();
            rig.Capture();
            rig.Root.transform.SetPositionAndRotation(new Vector3(10, 4, -7), Quaternion.Euler(17, 80, 23));
            rig.Root.transform.localScale = Vector3.one * 2;
            rig.Solver.Solve();
            Position(rig.Solver.Chain.Joints[1].ReferenceLocalOffset, Vector3.right * 2);
            Assert.That(rig.Solver.Chain.Joints[2].ReferenceLocalOffsetLength, Is.EqualTo(2).Within(.0001f));
        }

        [Test]
        public void SkippedJoint_UsesSavedIntermediatePoseAndScale()
        {
            using var rig = new Rig();
            Transform spacer = Child(rig.First, "Spacer", new Vector3(.2f, .3f, 0));
            rig.Middle.SetParent(spacer, false);
            spacer.localRotation = Quaternion.Euler(0, 0, 40);
            spacer.localScale = Vector3.one * 1.5f;
            Vector3 offset = Quaternion.Inverse(rig.First.rotation) * (rig.Middle.position - rig.First.position);
            Quaternion rotation = Quaternion.Inverse(rig.First.rotation) * rig.Middle.rotation;
            rig.Capture();
            spacer.localRotation = Quaternion.Euler(0, 0, -25);
            rig.Solver.Solve();
            Position(rig.Solver.Chain.Joints[1].ReferenceLocalOffset, offset);
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, rotation);
        }

        [Test]
        public void HingeAndEditorGizmo_UseSavedReferenceFollowingCurrentParent()
        {
            using var rig = new Rig();
            var hinge = rig.Middle.gameObject.AddComponent<HingeIKJoint>();
            hinge.hingeMinAngle = 0;
            hinge.hingeMaxAngle = 30;
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 20);
            rig.Capture();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 100);
            rig.First.localRotation = Quaternion.Euler(15, 40, 0);
            rig.Solver.Solve();
            SolverJoint joint = rig.Solver.Chain.Joints[1];
            Quaternion reference = rig.First.rotation * Quaternion.Euler(0, 0, 20);
            Quaternion clamped = joint.ClampRotation(rig.First.rotation, rig.Middle.rotation,
                reference * Quaternion.AngleAxis(70, Vector3.forward));
            Rotation(clamped, reference * Quaternion.AngleAxis(30, Vector3.forward));
            Rotation(ConstrainedJointGizmos.GetReferenceFrame(hinge).rotation, reference);
            rig.Middle.localRotation = Quaternion.Euler(0, 0, -90);
            Rotation(ConstrainedJointGizmos.GetReferenceFrame(hinge).rotation, reference);
        }

        [Test]
        public void Slider_KeepsSavedAxisAndOriginWhenConstraintIsRebound()
        {
            using var rig = new Rig();
            var slider = rig.Middle.gameObject.AddComponent<SliderIKJoint>();
            slider.minLength = -.25f;
            slider.maxLength = .5f;
            rig.Middle.localRotation = Quaternion.Euler(0, 90, 0);
            rig.Capture();
            rig.Middle.localPosition = Vector3.right * 1.4f;
            rig.Middle.localRotation = Quaternion.identity;
            // CCD does not solve sliders and logs a warning. The test only needs the chain that Solve builds.
            LogAssert.Expect(LogType.Warning, new Regex("slider", RegexOptions.IgnoreCase));
            rig.Solver.Solve();
            var segment = (SliderSegmentConstraint)rig.Solver.Chain.Joints[1].Segment;
            Position(segment.SlideAxisParentLocal, Vector3.right);
            Assert.That(segment.ReferenceSlideOffset, Is.EqualTo(1).Within(.0001f));
            slider.jointIsEnabled = false;
            rig.Solver.Chain.RefreshConstraintBindings();
            slider.jointIsEnabled = true;
            rig.Solver.Chain.RefreshConstraintBindings();
            segment = (SliderSegmentConstraint)rig.Solver.Chain.Joints[1].Segment;
            Position(segment.SlideAxisParentLocal, Vector3.right);
            Position(segment.GetReferenceLocalOffset(), Vector3.right);
        }

        [Test]
        public void JointMissingFromReferencePose_DisablesSolverWithoutMovingIt()
        {
            using var rig = new Rig();
            rig.Capture();
            Transform added = Child(rig.Middle, "Added", Vector3.right);
            SetChain(rig.Solver, rig.First, rig.Middle, added);
            string before = EditorJsonUtility.ToJson(rig.Middle);
            LogAssert.Expect(LogType.Error, new Regex("'Added' is not in the reference pose"));
            Assert.That(rig.Solver.Solve(), Is.False);
            Assert.That(rig.Solver.enabled, Is.False);
            Assert.That(rig.Solver.SnapToSolution(), Is.False);
            Assert.That(EditorJsonUtility.ToJson(rig.Middle), Is.EqualTo(before));
        }

        [Test]
        public void InspectorAssignment_ReinitializesWithTheNewPose()
        {
            using var rig = new Rig();
            rig.Solver.Solve();
            rig.First.localRotation = Quaternion.Euler(0, 0, 30);
            rig.Pose = rig.Root.AddComponent<IKReferencePose>();
            rig.Pose.Capture();
            using (var serialized = new SerializedObject(rig.Solver))
            {
                serialized.FindProperty("referencePose").objectReferenceValue = rig.Pose;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            rig.First.localRotation = Quaternion.Euler(0, 0, 70);
            Assert.That(rig.Solver.Solve(), Is.True);
            Rotation(rig.Solver.Chain.Joints[0].ReferenceLocalRotation, Quaternion.Euler(0, 0, 30));
        }

        [Test]
        public void AimAndMultiFABRIK_ReadTheSharedReferencePose()
        {
            using var rig = new Rig();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 15);
            rig.Capture();
            var aim = rig.Root.AddComponent<AimIKSolver>();
            aim.Target = rig.Target;
            aim.AimTransform = rig.Tip;
            aim.SetChain(new[] { rig.First, rig.Middle });
            aim.ReferencePose = rig.Pose;
            var multi = rig.Root.AddComponent<MultiFABRIKSolver>();
            multi.AddChain("Main", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            multi.ReferencePose = rig.Pose;
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 75);
            Assert.That(aim.Solve(), Is.True);
            Assert.That(multi.Solve(), Is.True);
            Rotation(aim.Chain.Joints[1].ReferenceLocalRotation, Quaternion.Euler(0, 0, 15));
            Rotation(multi.Chain.Joints[1].ReferenceLocalRotation, Quaternion.Euler(0, 0, 15));
        }

        [Test]
        public void SharedJointAtDifferentIndices_ReadsTheSameReference()
        {
            using var rig = new Rig();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 20);
            rig.Capture();
            var shorter = rig.Root.AddComponent<CCDIKSolver>();
            shorter.Target = rig.Target;
            shorter.MaxIterations = 0;
            SetChain(shorter, rig.Middle, rig.Tip);
            shorter.ReferencePose = rig.Pose;
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 75);
            Assert.That(shorter.Solve(), Is.True);
            Assert.That(rig.Solver.Solve(), Is.True);
            Rotation(shorter.Chain.Joints[0].ReferenceLocalRotation, rig.Solver.Chain.Joints[1].ReferenceLocalRotation);
        }

        [Test]
        public void ReferencePose_SurvivesPrefabSaveAndLoad()
        {
            using var rig = new Rig();
            rig.First.localRotation = Quaternion.Euler(0, 0, 40);
            rig.Capture();
            rig.First.localRotation = Quaternion.identity;
            rig.Target.SetParent(rig.Root.transform);
            string path = "Assets/OpenIKReferencePoseTest_" + Guid.NewGuid().ToString("N") + ".prefab";
            GameObject loaded = null;
            try
            {
                PrefabUtility.SaveAsPrefabAsset(rig.Root, path);
                loaded = PrefabUtility.LoadPrefabContents(path);
                var solver = loaded.GetComponent<CCDIKSolver>();
                Assert.That(solver.ReferencePose, Is.SameAs(loaded.GetComponent<IKReferencePose>()));
                Assert.That(solver.Solve(), Is.True);
                Rotation(solver.Chain.Joints[0].ReferenceLocalRotation, Quaternion.Euler(0, 0, 40));
            }
            finally
            {
                if (loaded != null) PrefabUtility.UnloadPrefabContents(loaded);
                AssetDatabase.DeleteAsset(path);
            }
        }

        [Test]
        public void Duplicate_ReadsItsOwnReferencePose()
        {
            using var rig = new Rig();
            rig.Capture();
            GameObject clone = Object.Instantiate(rig.Root);
            try
            {
                var solver = clone.GetComponent<CCDIKSolver>();
                Assert.That(solver.ChainJoints[0], Is.Not.SameAs(rig.First));
                Assert.That(solver.ReferencePose, Is.SameAs(clone.GetComponent<IKReferencePose>()));
                Assert.That(solver.Solve(), Is.True);
            }
            finally { Object.DestroyImmediate(clone); }
        }

        [Test]
        public void PosingAndSolving_DoNotModifyReferencePose()
        {
            using var rig = new Rig();
            rig.Capture();
            string saved = EditorJsonUtility.ToJson(rig.Pose);
            for (int i = 0; i < 6; i++)
            {
                rig.First.localRotation = Quaternion.Euler(10 * i, 20 * i, 30 * i);
                rig.Middle.localRotation = Quaternion.Euler(0, 0, 15 * i);
                rig.Solver.SolveFromReferencePose = i % 2 == 0;
                Assert.That(rig.Solver.Solve(), Is.True);
                Assert.That(rig.Solver.SnapToSolution(), Is.True);
            }
            Assert.That(EditorJsonUtility.ToJson(rig.Pose), Is.EqualTo(saved));
        }

        [TestCase(true)]
        [TestCase(false)]
        public void ResetBeforeAnimation_PutsJointsBackInTheirInitialPose(bool reset)
        {
            using var rig = new Rig();
            rig.First.localRotation = Quaternion.Euler(0, 0, 10);
            rig.Solver.ResetBeforeAnimation = reset;
            rig.Solver.Solve();
            // An earlier IK result that the Animator did not overwrite.
            rig.First.localRotation = Quaternion.Euler(0, 0, 60);
            typeof(OpenIKSolverBase).GetMethod("Update", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(rig.Solver, null);
            Rotation(rig.First.localRotation, Quaternion.Euler(0, 0, reset ? 10 : 60));
        }

        [Test]
        public void SavedReference_SteadyStateSolveDoesNotAllocate()
        {
            using var rig = new Rig();
            rig.Capture();
            rig.Solver.Solve();
            rig.Solver.Solve();
            Assert.That(() => { rig.Solver.Solve(); },
                UnityEngine.TestTools.Constraints.ConstraintExtensions.AllocatingGCMemory(Is.Not));
        }

        [Test]
        public void MultiFABRIK_AddChain_ReadsReferenceWithoutRestoringTransforms()
        {
            using var rig = new Rig();
            Transform branch = Child(rig.First, "Branch", Vector3.up);
            branch.localRotation = Quaternion.Euler(0, 0, 35);
            rig.Capture();
            var multi = rig.Root.AddComponent<MultiFABRIKSolver>();
            multi.AddChain("Main", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            multi.ReferencePose = rig.Pose;
            Assert.That(multi.Solve(), Is.True);
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 40);
            branch.localRotation = Quaternion.identity;
            Quaternion before = rig.Middle.rotation;
            multi.AddChain("Branch", new[] { rig.First, branch }, rig.Target);
            Rotation(rig.Middle.rotation, before);
            Assert.That(multi.Solve(), Is.True);
            SolverJoint added = Array.Find(multi.Chain.Joints, joint => joint.Transform == branch);
            Rotation(added.ReferenceLocalRotation, Quaternion.Euler(0, 0, 35));
        }

        private static void SetChain(SingleChainSolverBase solver, params Transform[] joints) =>
            typeof(SingleChainSolverBase).GetField("chainJoints", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(solver, new List<Transform>(joints));

        private static void Rotation(Quaternion actual, Quaternion expected) =>
            Assert.That(Quaternion.Angle(actual, expected), Is.LessThan(.05f));

        private static void Position(Vector3 actual, Vector3 expected) =>
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(.0001f));

        private static Transform Child(Transform parent, string name, Vector3 localPosition)
        {
            var child = new GameObject(name).transform;
            child.SetParent(parent, false);
            child.localPosition = localPosition;
            return child;
        }

        // Implements only the members that existed before 1.0.0, like a user's existing constraint.
        private sealed class LegacySegmentConstraint : ISegmentConstraint
        {
            public int ResetCount;
            public float MaxReach => 1;
            public bool RequiresExplicitTransformPosition => false;
            public int DofCount => 0;
            public void ResetToRest() => ResetCount++;
            public Vector3 GetRestLocalOffset() => Vector3.up;
            public Vector3 GetCurrentLocalOffset() => Vector3.up;
            public Vector3 ConstrainParentPosition(in ISegmentConstraint.SolveContext context) => context.ParentPosition;
            public Vector3 ConstrainChildPosition(in ISegmentConstraint.SolveContext context) => context.ChildPosition;
            public void SyncFromLocalOffset(Vector3 localOffset) { }
            public SolverDofType GetDofType(int dofIndex) => SolverDofType.Translation;
            public Vector3 GetDofAxisWorld(int dofIndex, in IJacobianDofProvider.Context context) => Vector3.zero;
            public void ApplyDofDelta(int dofIndex, float delta, in IJacobianDofProvider.Context context) { }
        }

        private sealed class Rig : IDisposable
        {
            public readonly GameObject Root;
            public readonly Transform First, Middle, Tip, Target;
            public readonly CCDIKSolver Solver;
            public IKReferencePose Pose;

            public Rig()
            {
                Root = new GameObject("Rig");
                Root.SetActive(false);
                First = Child(Root.transform, "First", Vector3.zero);
                Middle = Child(First, "Middle", Vector3.right);
                Tip = Child(Middle, "Tip", Vector3.right);
                Target = new GameObject("Target").transform;
                Target.position = new Vector3(1, 1, 0);
                Solver = Root.AddComponent<CCDIKSolver>();
                Solver.Target = Target;
                Solver.MaxIterations = 0;
                SetChain(Solver, First, Middle, Tip);
            }

            // Captures the whole rig and assigns the pose to the main solver.
            public void Capture()
            {
                Pose = Root.AddComponent<IKReferencePose>();
                Pose.Capture();
                Solver.ReferencePose = Pose;
            }

            public void Dispose()
            {
                Object.DestroyImmediate(Root);
                if (Target != null) Object.DestroyImmediate(Target.gameObject);
            }
        }
    }
}
