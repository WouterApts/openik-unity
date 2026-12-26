using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using UnityEditor;
using UnityEngine;
using UnityEngine.TestTools;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    public class RigPosingTests
    {
        [TearDown]
        public void TearDown() => RigPosingTool.Done();

        [Test]
        public void ApplyToRig_RestoresTheReferencePose()
        {
            using var rig = new Rig();
            var pose = rig.Root.AddComponent<IKReferencePose>();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 30);
            pose.Capture();
            rig.Middle.localRotation = Quaternion.Euler(10, 0, 80);
            rig.Tip.localPosition = Vector3.up;
            pose.Apply();
            Rotation(rig.Middle.localRotation, Quaternion.Euler(0, 0, 30));
            Position(rig.Tip.localPosition, Vector3.right);
        }

        [Test]
        public void FindRigRoot_PrefersNearestReferencePose_AndSupportsRigsWithoutOne()
        {
            using var rig = new Rig();
            Assert.That(RigPosingTool.FindRigRoot(rig.Target.gameObject), Is.SameAs(rig.Root));
            rig.Root.AddComponent<Animator>();
            var reference = rig.Root.AddComponent<IKReferencePose>();
            Assert.That(RigPosingTool.FindRigRoot(rig.Middle.gameObject), Is.SameAs(reference.gameObject));
            var nested = rig.First.gameObject.AddComponent<IKReferencePose>();
            Assert.That(RigPosingTool.FindRigRoot(rig.Middle.gameObject), Is.SameAs(nested.gameObject));
            Assert.That(RigPosingTool.FindRigRoot(null), Is.Null);
        }

        [Test]
        public void RegisteredAdapter_DrivesSolvingAndClipTransforms()
        {
            using var rig = new Rig();
            Transform control = Child(rig.Root.transform, "Custom Control", Vector3.zero);
            Transform held = Child(rig.Tip, "Held", Vector3.forward);
            RigPosingTool.RegisterAdapter<CCDIKSolver>((solver, bindings) =>
            {
                bindings.Targets.Add(control);
                bindings.Joints.AddRange(solver.ChainJoints);
                bindings.Ends.Add(rig.Tip);
            });
            try
            {
                RigPosingTool.Start(rig.Root);
                Assert.That(RigPosingTool.ClipTransforms(), Does.Contain(held));
                Quaternion before = rig.Middle.rotation;
                MoveTarget(rig, new Vector3(.5f, 1.5f, 0));
                RigPosingTool.Update();
                Rotation(rig.Middle.rotation, before);
                control.position = Vector3.up;
                RigPosingTool.Update();
                Assert.That(Vector3.Distance(rig.Tip.position, rig.Target.position), Is.LessThan(.01f));
            }
            finally
            {
                RigPosingTool.Done();
                RigPosingTool.UnregisterAdapter<CCDIKSolver>();
            }
            Assert.That(RigPosingTool.GetBindings(rig.Solver).Targets, Does.Contain(rig.Target));
        }

        [Test]
        public void BuiltInBindings_ListEachChainSeparately_ForShowJoints()
        {
            using var rig = new Rig();
            Transform branch = Child(rig.Middle, "Branch", Vector3.up);
            Transform branchTip = Child(branch, "Branch Tip", Vector3.up);
            var tree = rig.Root.AddComponent<MultiFABRIKSolver>();
            tree.AddChain("Main", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            tree.AddChain("Branch", new[] { rig.Middle, branch, branchTip });

            Assert.That(RigPosingTool.GetBindings(rig.Solver).Chains, Is.EqualTo(new[] { new[] { rig.First, rig.Middle, rig.Tip } }));
            Assert.That(RigPosingTool.GetBindings(tree).Chains, Is.EqualTo(new[]
            {
                new[] { rig.First, rig.Middle, rig.Tip },
                new[] { rig.Middle, branch, branchTip },
            }));
        }

        [Test]
        public void ReferencePreview_UsesCapturedPose_WithoutChangingTheRigOrRunningItsScripts()
        {
            using var rig = new Rig();
            var pose = rig.Root.AddComponent<IKReferencePose>();
            rig.Root.AddComponent<ReferencePreviewProbe>();
            GameObject mesh = GameObject.CreatePrimitive(PrimitiveType.Cube);
            mesh.transform.SetParent(rig.Middle, false);
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 30);
            pose.Capture();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 80);
            rig.Root.SetActive(true);
            ReferencePreviewProbe.EnableCount = 0;
            ReferencePreviewProbe.ValidateCount = 0;
            int scenes = UnityEditor.SceneManagement.EditorSceneManager.previewSceneCount;
            GameObject model;
            using (var preview = new ReferencePosePreview(pose))
            {
                model = preview.Model;
                Assert.That(preview.HasModel, Is.True);
                Rotation(model.transform.Find("First/Middle").localRotation, Quaternion.Euler(0, 0, 30));
                Rotation(rig.Middle.localRotation, Quaternion.Euler(0, 0, 80));
                Assert.That(model.GetComponentsInChildren<MonoBehaviour>(true), Is.Empty);
                Assert.That(ReferencePreviewProbe.EnableCount, Is.Zero);
                Assert.That(ReferencePreviewProbe.ValidateCount, Is.Zero);
                Assert.That(AnimationMode.InAnimationMode(), Is.False);
            }
            Assert.That(model == null, Is.True);
            Assert.That(UnityEditor.SceneManagement.EditorSceneManager.previewSceneCount, Is.EqualTo(scenes));
        }

        [Test]
        public void ReferencePreview_RejectsReparentedCapturedObjects_WithoutMovingThem()
        {
            using var rig = new Rig();
            var pose = rig.Root.AddComponent<IKReferencePose>();
            pose.Capture();
            rig.Target.SetParent(null);
            rig.Target.position = new Vector3(3, 4, 5);
            try
            {
                Assert.Throws<InvalidOperationException>(() => new ReferencePosePreview(pose));
                Position(rig.Target.position, new Vector3(3, 4, 5));
            }
            finally { Object.DestroyImmediate(rig.Target.gameObject); }
        }

        [UnityTest]
        public IEnumerator ReferencePreview_NavigationPersistsWithoutReportingComponentEdits()
        {
            using var rig = new Rig();
            var pose = rig.Root.AddComponent<IKReferencePose>();
            pose.Capture();
            var inspector = UnityEditor.Editor.CreateEditor(pose);
            var previewField = typeof(IKReferencePoseEditor).GetField("_preview", BindingFlags.Instance | BindingFlags.NonPublic);
            var preview = new ReferencePosePreview(pose);
            previewField.SetValue(inspector, preview);
            var host = ScriptableObject.CreateInstance<PreviewNavigationHost>();
            host.DrawPreview = () => ((ReferencePosePreview)previewField.GetValue(inspector))?.Draw(new Rect(0, 0, 400, 260));
            try
            {
                host.position = new Rect(100, 100, 400, 260);
                host.ShowUtility();
                for (int i = 0; i < 10 && !host.Painted; i++) { host.Repaint(); yield return null; }
                Assert.That(host.Painted, Is.True);
                var orbit = typeof(ReferencePosePreview).GetField("_orbit", BindingFlags.Instance | BindingFlags.NonPublic);
                var zoom = typeof(ReferencePosePreview).GetField("_zoom", BindingFlags.Instance | BindingFlags.NonPublic);
                var pan = typeof(ReferencePosePreview).GetField("_pan", BindingFlags.Instance | BindingFlags.NonPublic);
                var beforeOrbit = (Vector2)orbit.GetValue(preview);
                var beforeZoom = (float)zoom.GetValue(preview);
                host.SendEvent(new Event { type = EventType.MouseDown, button = 0, mousePosition = new Vector2(200, 130) });
                host.SendEvent(new Event { type = EventType.MouseDrag, button = 0, mousePosition = new Vector2(240, 150), delta = new Vector2(40, 20) });
                host.SendEvent(new Event { type = EventType.MouseUp, button = 0, mousePosition = new Vector2(240, 150) });
                var afterOrbit = (Vector2)orbit.GetValue(preview);
                host.SendEvent(new Event { type = EventType.MouseDown, button = 1, mousePosition = new Vector2(200, 130) });
                host.SendEvent(new Event { type = EventType.MouseDrag, button = 1, mousePosition = new Vector2(230, 140), delta = new Vector2(30, 10) });
                host.SendEvent(new Event { type = EventType.MouseUp, button = 1, mousePosition = new Vector2(230, 140) });
                var afterPan = (Vector3)pan.GetValue(preview);
                Assert.That(afterPan, Is.Not.EqualTo(Vector3.zero));
                Assert.That(orbit.GetValue(preview), Is.EqualTo(afterOrbit), "Right-drag pans without orbiting.");
                host.SendEvent(new Event { type = EventType.ScrollWheel, mousePosition = new Vector2(200, 130), delta = new Vector2(0, -3) });
                var afterZoom = (float)zoom.GetValue(preview);
                Assert.That(afterOrbit, Is.Not.EqualTo(beforeOrbit));
                Assert.That(afterZoom, Is.Not.EqualTo(beforeZoom));
                Assert.That(host.ReportedChange, Is.False, "Preview navigation must not mark the inspected component as edited.");
                for (int i = 0; i < 5; i++) { host.Repaint(); yield return null; }
                Assert.That(previewField.GetValue(inspector), Is.SameAs(preview),
                    "Recreating the preview loses its orbit and zoom state.");
                Assert.That(orbit.GetValue(preview), Is.EqualTo(afterOrbit));
                Assert.That(zoom.GetValue(preview), Is.EqualTo(afterZoom));
                Assert.That(pan.GetValue(preview), Is.EqualTo(afterPan));
            }
            finally
            {
                host.Close();
                Object.DestroyImmediate(inspector);
            }
        }

        private sealed class PreviewNavigationHost : EditorWindow
        {
            internal Action DrawPreview;
            internal bool Painted, ReportedChange;

            private void OnGUI()
            {
                GUI.changed = false;
                DrawPreview?.Invoke();
                ReportedChange |= GUI.changed;
                if (Event.current.type == EventType.Repaint) Painted = true;
            }
        }

        [TestCase("Left Thumb 1 Stretched", "LeftHand.Thumb.1 Stretched")]
        [TestCase("Right Little Spread", "RightHand.Little.Spread")]
        [TestCase("Left Hand Down-Up", "Left Hand Down-Up")]
        [TestCase("Chest Twist Left-Right", "Chest Twist Left-Right")]
        public void MuscleAttribute_UsesClipCurveNames(string muscle, string attribute) =>
            Assert.That(PoseClipWriter.MuscleAttribute(muscle), Is.EqualTo(attribute));

        [Test]
        public void SavedClip_StoresJointsAndHeldTransforms_AndResavingKeepsTheAsset()
        {
            using var rig = new Rig();
            var animator = rig.Root.AddComponent<Animator>();
            Transform held = Child(rig.Tip, "Held", Vector3.forward);
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 40);
            string path = "Assets/OpenIKPoseClipTest_" + Guid.NewGuid().ToString("N") + ".anim";
            try
            {
                var clip = PoseClipWriter.Save(path, PoseClipWriter.Sample(animator, new[] { rig.First, rig.Middle, rig.Tip, held }));
                Assert.That(Value(clip, "First/Middle", "m_LocalRotation.z"), Is.EqualTo(rig.Middle.localRotation.z).Within(1e-5f));
                Assert.That(Value(clip, "First/Middle/Tip/Held", "m_LocalPosition.z"), Is.EqualTo(1f).Within(1e-5f));
                Assert.That(AnimationUtility.GetAnimationClipSettings(clip).hasAdditiveReferencePose, Is.False);
                string guid = AssetDatabase.AssetPathToGUID(path);

                rig.Middle.localRotation = Quaternion.Euler(0, 0, 70);
                clip = PoseClipWriter.Save(path, PoseClipWriter.Sample(animator, new[] { rig.First, rig.Middle, rig.Tip, held }));
                Assert.That(AssetDatabase.AssetPathToGUID(path), Is.EqualTo(guid));
                Assert.That(Value(clip, "First/Middle", "m_LocalRotation.z"), Is.EqualTo(rig.Middle.localRotation.z).Within(1e-5f));
            }
            finally { AssetDatabase.DeleteAsset(path); }
        }

        [Test]
        public void ApplyClip_PutsTheRigInTheClipPose_AndUndoRestoresIt()
        {
            using var rig = new Rig();
            var animator = rig.Root.AddComponent<Animator>();
            rig.Middle.localRotation = Quaternion.Euler(0, 0, 50);
            string path = "Assets/OpenIKPoseClipTest_" + Guid.NewGuid().ToString("N") + ".anim";
            try
            {
                var clip = PoseClipWriter.Save(path, PoseClipWriter.Sample(animator, new[] { rig.First, rig.Middle, rig.Tip }));
                rig.Middle.localRotation = Quaternion.Euler(0, 0, -20);
                RigPosingTool.Start(rig.Root);
                Quaternion beforeClip = rig.Middle.localRotation;
                Undo.FlushUndoRecordObjects();
                Undo.IncrementCurrentGroup();
                RigPosingTool.ApplyClip(clip);
                Rotation(rig.Middle.localRotation, Quaternion.Euler(0, 0, 50));
                Assert.That(AnimationMode.InAnimationMode(), Is.False);

                // Applying moves no target, so posing must leave the imported pose alone.
                RigPosingTool.Update();
                Rotation(rig.Middle.localRotation, Quaternion.Euler(0, 0, 50));
                Undo.FlushUndoRecordObjects();
                Undo.PerformUndo();
                Rotation(rig.Middle.localRotation, beforeClip);
            }
            finally { AssetDatabase.DeleteAsset(path); }
        }

        [Test]
        public void MovingATarget_SolvesTheChain_AndCancelRestoresEverything()
        {
            using var rig = new Rig();
            Quaternion middle = rig.Middle.rotation;
            Vector3 target = rig.Target.position;
            RigPosingTool.Start(rig.Root);
            Assert.That(RigPosingTool.Rig, Is.SameAs(rig.Root));

            RigPosingTool.Update();
            Rotation(rig.Middle.rotation, middle);

            MoveTarget(rig, new Vector3(0.5f, 1.5f, 0));
            RigPosingTool.Update();
            Assert.That(Vector3.Distance(rig.Tip.position, rig.Target.position), Is.LessThan(.01f));

            RigPosingTool.Cancel();
            Assert.That(RigPosingTool.Rig, Is.Null);
            Rotation(rig.Middle.rotation, middle);
            Position(rig.Target.position, target);
        }

        [Test]
        public void UndoRedo_RefreshesConvergence_WithoutChangingTheRestoredPose()
        {
            using var rig = new Rig();
            RigPosingTool.Start(rig.Root);
            MoveTarget(rig, rig.Tip.position);
            RigPosingTool.Update();
            Assert.That(rig.Solver.LastSolution.Converged, Is.True);
            Transform[] transforms = { rig.First, rig.Middle, rig.Tip, rig.Target };
            var reached = transforms.Select(t => new Pose(t.position, t.rotation)).ToArray();
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();

            MoveTarget(rig, new Vector3(4, 4, 0));
            RigPosingTool.Update();
            Assert.That(rig.Solver.LastSolution.Converged, Is.False);
            var unreached = transforms.Select(t => new Pose(t.position, t.rotation)).ToArray();
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();

            Undo.PerformUndo();
            Assert.That(rig.Solver.LastSolution.Converged, Is.True, "Undo must refresh the cached convergence result.");
            RigPosingTool.Update();
            AssertPose(reached);

            Undo.PerformRedo();
            Assert.That(rig.Solver.LastSolution.Converged, Is.False, "Redo must refresh the cached convergence result too.");
            RigPosingTool.Update();
            AssertPose(unreached);

            void AssertPose(Pose[] expected)
            {
                for (int i = 0; i < transforms.Length; i++)
                {
                    Position(transforms[i].position, expected[i].position);
                    Rotation(transforms[i].rotation, expected[i].rotation);
                }
            }
        }

        [Test]
        public void Done_KeepsThePose_AsOneUndoStep()
        {
            using var rig = new Rig();
            Quaternion first = rig.First.rotation;
            RigPosingTool.Start(rig.Root);
            MoveTarget(rig, new Vector3(0.5f, 1.5f, 0));
            RigPosingTool.Update();
            MoveTarget(rig, new Vector3(-0.5f, 1.5f, 0));
            RigPosingTool.Update();
            Quaternion posed = rig.First.rotation;

            RigPosingTool.Done();
            Rotation(rig.First.rotation, posed);
            Undo.PerformUndo();
            Rotation(rig.First.rotation, first);
            Position(rig.Target.position, new Vector3(1, 1, 0));
        }

        [Test]
        public void UnselectedSolver_DoesNotSolve()
        {
            using var rig = new Rig();
            var aim = rig.Root.AddComponent<AimIKSolver>();
            aim.Target = rig.Target;
            aim.AimTransform = rig.Tip;
            aim.SetChain(new[] { rig.First });
            Object.DestroyImmediate(rig.Solver);
            Quaternion first = rig.First.rotation;
            RigPosingTool.Start(rig.Root);
            MoveTarget(rig, new Vector3(0, 2, 0));
            RigPosingTool.Update();
            Rotation(rig.First.rotation, first);
        }

        [Test]
        public void ChangingWeight_ReusesIncomingPoseWithoutAccumulatingIK()
        {
            using var rig = new Rig();
            RigPosingTool.Start(rig.Root);
            Quaternion incoming = rig.First.localRotation;
            MoveTarget(rig, new Vector3(0, 2, 0));
            RigPosingTool.Update();
            Quaternion full = rig.First.localRotation;
            Assert.That(Quaternion.Angle(incoming, full), Is.GreaterThan(10f));
            foreach (float weight in new[] { 0.5f, 0.25f, 0.75f, 0f, 1f })
            {
                rig.Solver.Weight = weight;
                RigPosingTool.Update();
                Rotation(rig.First.localRotation, Quaternion.Slerp(incoming, full, weight));
                RigPosingTool.Update();
                Rotation(rig.First.localRotation, Quaternion.Slerp(incoming, full, weight));
            }
        }

        [Test]
        public void UndoingWeight_KeepsThePoseUsedForBlending()
        {
            using var rig = new Rig();
            RigPosingTool.Start(rig.Root);
            Quaternion incoming = rig.First.localRotation;
            MoveTarget(rig, new Vector3(0, 2, 0));
            RigPosingTool.Update();
            Quaternion full = rig.First.localRotation;
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.RecordObject(rig.Solver, "Change weight");
            rig.Solver.Weight = 0.5f;
            RigPosingTool.Update();
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.PerformUndo();
            Assert.That(rig.Solver.Weight, Is.EqualTo(1f));
            Rotation(rig.First.localRotation, full);
            rig.Solver.Weight = 0.25f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, Quaternion.Slerp(incoming, full, 0.25f));
        }

        [Test]
        public void FullWeightDrag_KeepsThePoseFromBeforePosingForLaterWeightChanges()
        {
            using var rig = new Rig();
            RigPosingTool.Start(rig.Root);
            Quaternion first = rig.First.localRotation;
            Quaternion middle = rig.Middle.localRotation;
            for (int i = 1; i <= 10; i++)
            {
                MoveTarget(rig, Vector3.Lerp(new Vector3(1, 1, 0), new Vector3(-0.5f, 1.5f, 0), i / 10f));
                RigPosingTool.Update();
            }
            Quaternion fullFirst = rig.First.localRotation;
            Quaternion fullMiddle = rig.Middle.localRotation;

            rig.Solver.Weight = 0f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, first);
            Rotation(rig.Middle.localRotation, middle);
            rig.Solver.Weight = 0.5f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, Quaternion.Slerp(first, fullFirst, 0.5f));
            Rotation(rig.Middle.localRotation, Quaternion.Slerp(middle, fullMiddle, 0.5f));
            rig.Solver.Weight = 1f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, fullFirst);
            Rotation(rig.Middle.localRotation, fullMiddle);
        }

        [Test]
        public void UndoingADrag_RestoresThePoseUsedForBlending()
        {
            using var rig = new Rig();
            RigPosingTool.Start(rig.Root);
            Quaternion first = rig.First.localRotation;
            MoveTarget(rig, new Vector3(0, 2, 0));
            RigPosingTool.Update();
            Quaternion posed = rig.First.localRotation;
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();

            // One drag is one Undo step.
            for (int i = 1; i <= 5; i++)
            {
                MoveTarget(rig, Vector3.Lerp(new Vector3(0, 2, 0), new Vector3(-1, 1, 0), i / 5f));
                RigPosingTool.Update();
            }
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.PerformUndo();
            Rotation(rig.First.localRotation, posed);

            rig.Solver.Weight = 0.5f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, Quaternion.Slerp(first, posed, 0.5f));
            rig.Solver.Weight = 0f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, first);
        }

        [Test]
        public void UndoingAHandEdit_DoesNotBringItBackOnTheNextSolve()
        {
            using var rig = new Rig();
            rig.Solver.Weight = 0.5f;
            StartAndSolve(rig);
            Quaternion first = rig.First.localRotation;
            Quaternion middle = rig.Middle.localRotation;
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();

            // The next solve takes the edited joint into the incoming pose, in the same Undo step.
            Undo.RecordObject(rig.Middle, "Rotate joint");
            rig.Middle.localRotation = Quaternion.Euler(0, 0, -70);
            MoveTarget(rig, new Vector3(0.5f, 1.5f, 0));
            RigPosingTool.Update();
            Assert.That(Quaternion.Angle(rig.Middle.localRotation, middle), Is.GreaterThan(5f));
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.PerformUndo();
            Rotation(rig.Middle.localRotation, middle);

            rig.Solver.Weight = 0.25f;
            RigPosingTool.Update();
            rig.Solver.Weight = 0.5f;
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, first);
            Rotation(rig.Middle.localRotation, middle);
        }

        [TestCase(typeof(CCDIKSolver))]
        [TestCase(typeof(FABRIKSolver))]
        [TestCase(typeof(JacobianIKSolver))]
        [TestCase(typeof(TwoBoneIKSolver))]
        [TestCase(typeof(MultiFABRIKSolver))]
        public void Starting_DoesNotSolve_UntilAnInputMoves(Type solverType)
        {
            using var rig = new Rig();
            Object.DestroyImmediate(rig.Solver);
            var solver = rig.Root.AddComponent(solverType) as OpenIKSolverBase;
            var single = solver as SingleChainSolverBase;
            if (single != null)
            {
                single.Target = rig.Target;
                using var serialized = new SerializedObject(single);
                SerializedProperty joints = serialized.FindProperty("chainJoints");
                joints.arraySize = 3;
                joints.GetArrayElementAtIndex(0).objectReferenceValue = rig.First;
                joints.GetArrayElementAtIndex(1).objectReferenceValue = rig.Middle;
                joints.GetArrayElementAtIndex(2).objectReferenceValue = rig.Tip;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            else
            {
                var tree = solver as MultiFABRIKSolver;
                tree.AddChain("Arm", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            }
            int solves = 0;
            solver.Solved += _ => solves++;
            Quaternion middle = rig.Middle.localRotation;

            RigPosingTool.Start(rig.Root);
            for (int i = 0; i < 5; i++)
            {
                RigPosingTool.Update();
            }
            Assert.That(solves, Is.Zero);
            Rotation(rig.Middle.localRotation, middle);

            // A small move, so the first solve's target is one every solver reaches.
            MoveTarget(rig, rig.Target.position + new Vector3(0, 0, .001f));
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
            Assert.That(solver.ApplicationStatus.Applied, Is.True);
            Assert.That(Vector3.Distance(rig.Tip.position, rig.Target.position), Is.LessThan(.02f));
            for (int i = 0; i < 5; i++)
            {
                RigPosingTool.Update();
            }
            Assert.That(solves, Is.EqualTo(1));
        }

        [Test]
        public void SolveNow_SolvesOnlyAnEnabledSolver_OnceWithoutMovingAnInput()
        {
            using var rig = new Rig();
            Object.DestroyImmediate(rig.Solver);
            var aim = rig.Root.AddComponent<AimIKSolver>();
            aim.Target = rig.Target;
            aim.AimTransform = rig.Tip;
            aim.SetChain(new[] { rig.First });
            int solves = 0;
            aim.Solved += _ => solves++;
            var rows = new List<RigPosingTool.SolverRow>();
            RigPosingTool.Start(rig.Root);
            RigPosingTool.GetSolverRows(rows);
            Assert.That(rows.Single().Enabled, Is.False);

            RigPosingTool.SolveNow(aim);
            RigPosingTool.Update();
            Assert.That(solves, Is.Zero);

            RigPosingTool.SetSolverEnabled(aim, true);
            RigPosingTool.GetSolverRows(rows);
            Assert.That(rows.Single().Enabled, Is.True);
            RigPosingTool.SolveNow(aim);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
            Assert.That(aim.ApplicationStatus.Applied, Is.True);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
        }

        [Test]
        public void EnablingAim_WaitsForItsTargetToMove()
        {
            using var rig = new Rig();
            Object.DestroyImmediate(rig.Solver);
            var aim = rig.Root.AddComponent<AimIKSolver>();
            aim.Target = rig.Target;
            aim.AimTransform = rig.Tip;
            aim.SetChain(new[] { rig.First });
            int solves = 0;
            aim.Solved += _ => solves++;
            RigPosingTool.Start(rig.Root);
            Assert.That(solves, Is.Zero);
            Quaternion first = rig.First.localRotation;
            RigPosingTool.SetSolverEnabled(aim, true);
            RigPosingTool.Update();
            Assert.That(solves, Is.Zero);
            Rotation(rig.First.localRotation, first);
            MoveTarget(rig, new Vector3(0, 2, 0));
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
            Assert.That(aim.ApplicationStatus.Applied, Is.True);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
        }

        [Test]
        public void InspectorSettings_CoalesceAndRefreshWithoutRebuildingTheReferencePose()
        {
            using var rig = new Rig();
            rig.Solver.MaxIterations = 1;
            int solves = 0;
            rig.Solver.Solved += _ => solves++;
            RigPosingTool.Start(rig.Root);
            MoveTarget(rig, new Vector3(.4f, 1.6f, 0));
            RigPosingTool.Update();
            SolverJoint[] joints = rig.Solver.Chain.Joints;
            Assert.That(rig.Solver.LastSolution.Converged, Is.False);
            SetInt(rig.Solver, "maxIterations", 100);
            SetFloat(rig.Solver, "tolerance", .01f);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(2));
            Assert.That(rig.Solver.LastSolution.Converged, Is.True);
            Assert.That(rig.Solver.Chain.Joints, Is.SameAs(joints));
            Rotation(joints[1].ReferenceLocalRotation, Quaternion.identity);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(2));
        }

        [TestCase(false)]
        [TestCase(true)]
        public void InspectorConstraintEdits_UpdateStaticAndDynamicSolvers_AndSupportUndo(bool staticConfiguration)
        {
            using var rig = new Rig();
            var hinge = rig.Middle.gameObject.AddComponent<HingeIKJoint>();
            hinge.zeroAngleOffset = 180f;
            hinge.hingeMinAngle = -180f;
            hinge.hingeMaxAngle = 180f;
            rig.Solver.StaticSolverConfiguration = staticConfiguration;
            StartAndSolve(rig);
            Quaternion before = rig.Middle.localRotation;
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            SetFloat(hinge, "hingeMinAngle", 0f);
            SetFloat(hinge, "hingeMaxAngle", 0f);
            RigPosingTool.Update();
            Assert.That(Quaternion.Angle(before, rig.Middle.localRotation), Is.GreaterThan(10f));
            Quaternion limited = rig.Middle.localRotation;
            Assert.That(rig.Solver.StaticSolverConfiguration, Is.EqualTo(staticConfiguration));
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, Quaternion.identity);
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.PerformUndo();
            RigPosingTool.Update();
            Rotation(rig.Middle.localRotation, before);
            Undo.PerformRedo();
            RigPosingTool.Update();
            Rotation(rig.Middle.localRotation, limited);
        }

        [Test]
        public void InspectorPoleWeight_UpdatesTheBendWithoutMovingTheTarget()
        {
            using var rig = new Rig();
            Transform pole = Child(rig.Root.transform, "Pole", Vector3.forward * 3f);
            rig.Solver.AddPole(rig.Middle, pole, 0f);
            StartAndSolve(rig);
            Vector3 before = rig.Middle.position;
            SetFloat(rig.Solver, "poles.Array.data[0].weight", 1f);
            RigPosingTool.Update();
            Assert.That(Vector3.Distance(before, rig.Middle.position), Is.GreaterThan(.1f));
            Assert.That(Vector3.Distance(rig.Tip.position, rig.Target.position), Is.LessThan(.01f));
            SetFloat(rig.Solver, "poles.Array.data[0].weight", 0f);
            RigPosingTool.Update();
            Position(rig.Middle.position, before);
        }

        [Test]
        public void ReplacingTarget_RebindsTheWatchedInputs()
        {
            using var rig = new Rig();
            Transform replacement = Child(rig.Root.transform, "Replacement", new Vector3(-1, 1, 0));
            int solves = 0;
            rig.Solver.Solved += _ => solves++;
            RigPosingTool.Start(rig.Root);
            using (var serialized = new SerializedObject(rig.Solver))
            {
                serialized.FindProperty("target").objectReferenceValue = replacement;
                serialized.ApplyModifiedProperties();
            }
            RigPosingTool.Update();
            Assert.That(Vector3.Distance(rig.Tip.position, replacement.position), Is.LessThan(.01f));
            Assert.That(solves, Is.EqualTo(1));
            rig.Target.position = Vector3.down;
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
            replacement.position = new Vector3(1, -1, 0);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(2));
        }

        [Test]
        public void RecapturingReferencePose_RebuildsFromTheNewCapture()
        {
            using var rig = new Rig();
            var reference = rig.Root.AddComponent<IKReferencePose>();
            reference.Capture();
            rig.Solver.ReferencePose = reference;
            RigPosingTool.Start(rig.Root);
            Quaternion displayed = rig.Middle.localRotation;
            Quaternion captured = Quaternion.Euler(0, 0, 30);
            rig.Middle.localRotation = captured;
            reference.Capture();
            rig.Middle.localRotation = displayed;
            EditorUtility.SetDirty(reference);
            RigPosingTool.Update();
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, captured);
        }

        [Test]
        public void EditingChainTopology_KeepsTheSessionReferencePose()
        {
            using var rig = new Rig();
            StartAndSolve(rig);
            Assert.That(Quaternion.Angle(rig.Middle.localRotation, Quaternion.identity), Is.GreaterThan(30f));
            using (var serialized = new SerializedObject(rig.Solver))
            {
                serialized.FindProperty("chainJoints").arraySize = 2;
                serialized.ApplyModifiedProperties();
            }
            RigPosingTool.Update();
            Assert.That(rig.Solver.Chain.Count, Is.EqualTo(2));
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, Quaternion.identity);
        }

        [Test]
        public void MultiChainSettings_TriggerSolving()
        {
            using var rig = new Rig();
            Object.DestroyImmediate(rig.Solver);
            var tree = rig.Root.AddComponent<MultiFABRIKSolver>();
            MultiFABRIKChain chain = tree.AddChain("Arm", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            RigPosingTool.Start(rig.Root);
            int solves = 0;
            tree.Solved += _ => solves++;
            SetFloat(chain, "tolerance", .02f);
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
            RigPosingTool.Update();
            Assert.That(solves, Is.EqualTo(1));
        }

        [Test]
        public void ReplacingAMultiChainComponent_RebuildsEvenWithTheSameJoints()
        {
            using var rig = new Rig();
            Object.DestroyImmediate(rig.Solver);
            var tree = rig.Root.AddComponent<MultiFABRIKSolver>();
            tree.AddChain("Arm", new[] { rig.First, rig.Middle, rig.Tip }, rig.Target);
            RigPosingTool.Start(rig.Root);
            Transform target = Child(rig.Root.transform, "Other target", new Vector3(-1, 1, 0));
            var replacement = rig.First.gameObject.AddComponent<MultiFABRIKChain>();
            using (var serialized = new SerializedObject(replacement))
            {
                SerializedProperty joints = serialized.FindProperty("joints");
                joints.arraySize = 2;
                joints.GetArrayElementAtIndex(0).objectReferenceValue = rig.Middle;
                joints.GetArrayElementAtIndex(1).objectReferenceValue = rig.Tip;
                serialized.FindProperty("target").objectReferenceValue = target;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            using (var serialized = new SerializedObject(tree))
            {
                serialized.FindProperty("chains.Array.data[0].chain").objectReferenceValue = replacement;
                serialized.ApplyModifiedProperties();
            }
            RigPosingTool.Update();
            Assert.That(Vector3.Distance(rig.Tip.position, target.position), Is.LessThan(.01f));
            Rotation(tree.Chain.Joints[1].ReferenceLocalRotation, Quaternion.identity);
        }

        [Test]
        public void PartialWeight_SettingsEditsDoNotAccumulateTheDisplayedPose()
        {
            using var rig = new Rig();
            rig.Solver.Weight = .5f;
            rig.Solver.SolveFromReferencePose = true;
            StartAndSolve(rig);
            Quaternion first = rig.First.localRotation;
            Quaternion middle = rig.Middle.localRotation;
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            for (int i = 0; i < 3; i++)
            {
                SetInt(rig.Solver, "maxIterations", 30 + i);
                RigPosingTool.Update();
                Rotation(rig.First.localRotation, first);
                Rotation(rig.Middle.localRotation, middle);
            }
            Undo.FlushUndoRecordObjects();
            Undo.IncrementCurrentGroup();
            Undo.PerformUndo();
            SetInt(rig.Solver, "maxIterations", 40);
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, first);
            Rotation(rig.Middle.localRotation, middle);
        }

        [Test]
        public void InvalidSetup_LeavesTheComponentEnabled_AndSolvesAfterCorrection()
        {
            using var rig = new Rig();
            rig.Solver.Target = null;
            RigPosingTool.Start(rig.Root);
            Assert.That(rig.Solver.enabled, Is.True);
            Rotation(rig.Middle.localRotation, Quaternion.identity);
            using (var serialized = new SerializedObject(rig.Solver))
            {
                serialized.FindProperty("target").objectReferenceValue = rig.Target;
                serialized.ApplyModifiedProperties();
            }
            RigPosingTool.Update();
            Assert.That(Vector3.Distance(rig.Tip.position, rig.Target.position), Is.LessThan(.01f));
        }

        [TestCase(0f)]
        [TestCase(.5f)]
        public void RemovingTheTarget_KeepsTheDisplayedPose(float weight)
        {
            using var rig = new Rig();
            rig.Solver.Weight = weight;
            StartAndSolve(rig);
            Quaternion first = rig.First.localRotation;
            Quaternion middle = rig.Middle.localRotation;
            using (var serialized = new SerializedObject(rig.Solver))
            {
                serialized.FindProperty("target").objectReferenceValue = null;
                serialized.ApplyModifiedProperties();
            }
            RigPosingTool.Update();
            RigPosingTool.Update();
            Rotation(rig.First.localRotation, first);
            Rotation(rig.Middle.localRotation, middle);
            Assert.That(rig.Solver.enabled, Is.True);
        }

        [Test]
        public void AddingAndRemovingAConstraint_PreservesTheSessionReferencePose()
        {
            using var rig = new Rig();
            StartAndSolve(rig);
            var hinge = Undo.AddComponent<HingeIKJoint>(rig.Middle.gameObject);
            Quaternion before = rig.Middle.localRotation;
            hinge.zeroAngleOffset = 180f;
            hinge.hingeMinAngle = 0f;
            hinge.hingeMaxAngle = 0f;
            EditorUtility.SetDirty(hinge);
            RigPosingTool.Update();
            Assert.That(rig.Solver.Chain.Joints[1].ConstrainedJoint, Is.SameAs(hinge));
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, Quaternion.identity);
            Assert.That(Quaternion.Angle(rig.Middle.localRotation, before), Is.GreaterThan(10f));

            Object.DestroyImmediate(hinge);
            RigPosingTool.Update();
            Assert.That(rig.Solver.Chain.Joints[1].ConstrainedJoint, Is.Null);
            Rotation(rig.Solver.Chain.Joints[1].ReferenceLocalRotation, Quaternion.identity);
        }

        private static void SetFloat(Object component, string property, float value)
        {
            using var serialized = new SerializedObject(component);
            serialized.FindProperty(property).floatValue = value;
            serialized.ApplyModifiedProperties();
        }

        private static void SetInt(Object component, string property, int value)
        {
            using var serialized = new SerializedObject(component);
            serialized.FindProperty(property).intValue = value;
            serialized.ApplyModifiedProperties();
        }

        private static void MoveTarget(Rig rig, Vector3 position)
        {
            Undo.RecordObject(rig.Target, "Move target");
            rig.Target.position = position;
        }

        // Posing starts without solving. Nudging the target makes the first solve.
        private static void StartAndSolve(Rig rig)
        {
            RigPosingTool.Start(rig.Root);
            MoveTarget(rig, rig.Target.position + new Vector3(0, 0, .001f));
            RigPosingTool.Update();
        }

        private static float Value(AnimationClip clip, string path, string property) =>
            AnimationUtility.GetEditorCurve(clip, EditorCurveBinding.FloatCurve(path, typeof(Transform), property)).keys[0].value;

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

        private sealed class Rig : IDisposable
        {
            public readonly GameObject Root;
            public readonly Transform First, Middle, Tip, Target;
            public readonly CCDIKSolver Solver;

            public Rig()
            {
                Root = new GameObject("Rig");
                Root.SetActive(false);
                First = Child(Root.transform, "First", Vector3.zero);
                Middle = Child(First, "Middle", Vector3.right);
                Tip = Child(Middle, "Tip", Vector3.right);
                Target = Child(Root.transform, "Target", new Vector3(1, 1, 0));
                Solver = Root.AddComponent<CCDIKSolver>();
                Solver.Target = Target;
                Solver.MaxIterations = 20;
                typeof(SingleChainSolverBase).GetField("chainJoints", BindingFlags.Instance | BindingFlags.NonPublic)
                    .SetValue(Solver, new List<Transform> { First, Middle, Tip });
            }

            public void Dispose()
            {
                RigPosingTool.Done();
                Object.DestroyImmediate(Root);
            }
        }
    }

    [ExecuteAlways]
    public sealed class ReferencePreviewProbe : MonoBehaviour
    {
        public static int EnableCount;
        public static int ValidateCount;
        private void OnEnable() => EnableCount++;
        private void OnValidate() => ValidateCount++;
    }
}
