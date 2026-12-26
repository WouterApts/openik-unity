using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Playables;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;
using UnityEngine.Timeline;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Timeline.Tests
{
    public sealed class TimelinePreviewTests
    {
        private const double FrameRate = 30.0;
        private const float Tolerance = 1e-4f;
        private const string SavedScenePath = "Temp/OpenIKTimelinePreviewTest.unity";

        private Shot _shot;

        [SetUp]
        public void SetUp()
        {
            _shot = new Shot();
        }

        [TearDown]
        public void TearDown()
        {
            if (AnimationMode.InAnimationMode())
            {
                AnimationMode.StopAnimationMode();
            }

            _shot.Dispose();
            File.Delete(SavedScenePath);
        }

        [TestCase(false, false)]
        [TestCase(true, false)]
        [TestCase(false, true)]
        public void Cache_MatchesPlayingForward(bool limitSpeed, bool resetBeforeAnimation)
        {
            if (limitSpeed)
            {
                _shot.LimitSpeed(60f);
            }
            _shot.Solver.ResetBeforeAnimation = resetBeforeAnimation;

            List<Quaternion[]> played = PlayForward();
            TimelinePreviewSimulation simulation = SimulateAll(_shot.CreateRig());

            for (int frame = 0; frame < played.Count; frame++)
            {
                simulation.Show(frame / FrameRate);
                AssertRotations(played[frame], _shot.ReadRotations(), $"frame {frame}");
            }
        }

        [Test]
        public void AnimatedWeight_CacheMatchesPlaybackIncludingZeroWeight()
        {
            _shot.AnimateWeight();
            _shot.Solver.ResetBeforeAnimation = true;
            List<Quaternion[]> played = PlayForward();
            TimelinePreviewSimulation simulation = SimulateAll(_shot.CreateRig());
            for (int frame = 0; frame < played.Count; frame++)
            {
                simulation.Show(frame / FrameRate);
                AssertRotations(played[frame], _shot.ReadRotations(), $"weighted frame {frame}");
            }
            Assert.That(_shot.Solver.Weight, Is.EqualTo(0f).Within(0.0001f));
        }

        [Test]
        public void Show_GivesTheSamePoseInAnyOrder()
        {
            TimelinePreviewSimulation simulation = SimulateAll(_shot.CreateRig());

            simulation.Show(1.0);
            Quaternion[] first = _shot.ReadRotations();
            simulation.Show(0.2);
            simulation.Show(1.9);
            simulation.Show(1.0);

            AssertRotations(first, _shot.ReadRotations(), "after jumping around");
        }

        [Test]
        public void Show_HoldsTheLatestFrameWhileSimulating()
        {
            var simulation = new TimelinePreviewSimulation(_shot.Director, _shot.CreateRig(), FrameRate);
            for (int i = 0; i < 5; i++)
            {
                simulation.Advance(0.0);
            }
            Assert.That(simulation.SimulatedFrames, Is.EqualTo(5), "Each call simulates at least one frame.");

            simulation.Show(4 / FrameRate);
            Quaternion[] latest = _shot.ReadRotations();
            simulation.Show(_shot.Director.duration);

            AssertRotations(latest, _shot.ReadRotations(), "past the simulated frames");
        }

        [Test]
        public void Advance_LeavesTheDirectorAtThePlayhead()
        {
            _shot.Director.time = 0.5;
            _shot.Director.Evaluate();

            SimulateAll(_shot.CreateRig());

            Assert.That(_shot.Director.time, Is.EqualTo(0.5).Within(1e-9));
            Assert.That(_shot.Target.localPosition.x, Is.EqualTo(_shot.TargetXAt(0.5f)).Within(Tolerance));
        }

        [Test]
        public void StoppingAnimationMode_RestoresJointsAndEnabledState()
        {
            Vector3[] positions = _shot.ReadPositions();
            Quaternion[] rotations = _shot.ReadRotations();

            AnimationMode.StartAnimationMode();
            TimelinePreviewRig rig = _shot.CreateRig();
            rig.RegisterJoints();
            TimelinePreviewSimulation simulation = SimulateAll(rig);
            simulation.Show(1.5);
            Assert.That(Quaternion.Angle(rotations[0], _shot.Joints[0].localRotation), Is.GreaterThan(1f), "The chain should have moved.");
            rig.EndSolvers();
            AnimationMode.StopAnimationMode();

            AssertRotations(rotations, _shot.ReadRotations(), "after preview");
            Assert.That(_shot.ReadPositions(), Is.EqualTo(positions));
            Assert.That(_shot.Solver.enabled, Is.True);
        }

        [Test]
        public void RegisterJoints_RepeatsAfterAnimationModeRestarts()
        {
            AnimationMode.StartAnimationMode();
            TimelinePreviewRig rig = _shot.CreateRig();
            rig.RegisterJoints();
            AnimationMode.StopAnimationMode();

            AnimationMode.StartAnimationMode();
            rig.RegisterJoints();

            Assert.That(AnimationMode.IsPropertyAnimated(_shot.Joints[0], "m_LocalRotation.w"), Is.True);
        }

        [Test]
        public void SavingDuringPreview_KeepsTheStartPose()
        {
            AnimationMode.StartAnimationMode();
            TimelinePreviewRig rig = _shot.CreateRig();
            rig.RegisterJoints();
            TimelinePreviewSimulation simulation = SimulateAll(rig);
            simulation.Show(1.5);

            bool saved = EditorSceneManager.SaveScene(_shot.Scene, SavedScenePath, true);
            Assert.That(saved, Is.True);

            foreach (string line in File.ReadAllLines(SavedScenePath))
            {
                if (line.Contains("m_LocalRotation:"))
                {
                    Assert.That(line, Does.Contain("{x: 0, y: 0, z: 0, w: 1}"));
                }
            }
        }

        [Test]
        public void Rig_SkipsSolversItCannotRun()
        {
            FABRIKSolver manual = _shot.AddSolver<FABRIKSolver>("Manual");
            manual.Target = _shot.Target;
            manual.UpdateMode = UpdateMode.Manual;

            FABRIKSolver invalid = _shot.AddSolver<FABRIKSolver>("Invalid");

            FABRIKSolver grounded = _shot.AddSolver<FABRIKSolver>("Grounded");
            grounded.Target = _shot.Target;
            var grounder = _shot.Add("Grounder").AddComponent<LegGrounder>();
            grounder.AddLeg(grounded);

            var rig = new TimelinePreviewRig(new OpenIKSolverBase[] { manual, invalid, grounded, _shot.Solver }, new[] { grounder });

            Assert.That(rig.Solvers, Is.EqualTo(new OpenIKSolverBase[] { _shot.Solver }));
            Assert.That(rig.Skipped, Is.EquivalentTo(new[] { "Manual (Manual mode)", "Invalid (invalid setup)", "Grounded (Leg Grounder)" }));
            Assert.That(invalid.enabled, Is.True, "Preview should not leave an invalid solver disabled.");
            LogAssert.NoUnexpectedReceived();
        }

        [Test]
        public void Rig_RunsChainsHigherInTheHierarchyFirst()
        {
            FABRIKSolver lower = _shot.AddSolver<FABRIKSolver>("Lower");
            lower.Target = _shot.Target;
            Shot.SetChain(lower, _shot.Joints[1], _shot.Joints[2]);

            var rig = new TimelinePreviewRig(new OpenIKSolverBase[] { lower, _shot.Solver }, Array.Empty<LegGrounder>());

            Assert.That(rig.Solvers[0], Is.EqualTo(_shot.Solver));
            Assert.That(rig.Solvers[1], Is.EqualTo(lower));
        }

        [Test]
        public void Rig_KeepsTheStartPoseOfJointsItAlreadyKnew()
        {
            Quaternion[] start = _shot.ReadRotations();
            TimelinePreviewRig first = _shot.CreateRig();
            _shot.Joints[0].localRotation = Quaternion.Euler(0f, 40f, 0f);

            TimelinePreviewRig second = _shot.CreateRig();
            second.CopyStartPose(first);
            second.WriteStartPose();

            AssertRotations(start, _shot.ReadRotations(), "after reading the rig again");
        }

        [Test]
        public void Simulation_FollowsAnAnimatedEnabledState()
        {
            _shot.AnimateSolverOffAt(1f);

            TimelinePreviewSimulation simulation = SimulateAll(_shot.CreateRig());

            simulation.Show(1.2);
            Quaternion[] held = _shot.ReadRotations();
            simulation.Show(1.9);
            AssertRotations(held, _shot.ReadRotations(), "while the solver is off");

            simulation.Show(0.1);
            Assert.That(Quaternion.Angle(held[0], _shot.Joints[0].localRotation), Is.GreaterThan(1f), "The solver should move the chain before it turns off.");
        }

        [Test]
        public void Watch_ReactsToTheTimelineClipsSolversJointsAndTargets()
        {
            Transform targetParent = _shot.Add("Target Parent").transform;
            _shot.Target.SetParent(targetParent, true);
            Transform pole = _shot.Add("Pole").transform;
            _shot.Solver.AddPole(_shot.Joints[1], pole);
            TimelinePreviewWatch watch = _shot.CreateWatch();

            Assert.That(watch.HasTimelineChanged(), Is.False);
            EditorUtility.SetDirty(_shot.Clip);
            Assert.That(watch.HasTimelineChanged(), Is.True, "A clip edit should count.");
            Assert.That(watch.HasTimelineChanged(), Is.False, "Each edit should count once.");

            Assert.That(watch.IsRelevant(_shot.Director), Is.True, "Director");
            Assert.That(watch.IsRelevant(_shot.Solver), Is.True, "Solver");
            Assert.That(watch.IsRelevant(_shot.Joints[1]), Is.True, "Joint");
            Assert.That(watch.IsRelevant(_shot.Joints[1].GetComponent<HingeIKJoint>()), Is.True, "Joint limit");
            Assert.That(watch.IsRelevant(_shot.Target), Is.True, "Target");
            Assert.That(watch.IsRelevant(targetParent), Is.True, "Target's parent");
            Assert.That(watch.IsRelevant(pole), Is.True, "Pole");
        }

        [Test]
        public void Watch_IgnoresUnrelatedObjects()
        {
            GameObject unrelated = _shot.Add("Unrelated");
            var light = unrelated.AddComponent<Light>();
            var otherDirector = _shot.Add("Other Director").AddComponent<PlayableDirector>();
            var otherClip = new AnimationClip();
            TimelinePreviewWatch watch = _shot.CreateWatch();

            EditorUtility.SetDirty(otherClip);
            Object.DestroyImmediate(otherClip);

            Assert.That(watch.HasTimelineChanged(), Is.False, "Another clip");
            Assert.That(watch.IsRelevant(unrelated), Is.False, "GameObject");
            Assert.That(watch.IsRelevant(unrelated.transform), Is.False, "Transform");
            Assert.That(watch.IsRelevant(light), Is.False, "Light");
            Assert.That(watch.IsRelevant(otherDirector), Is.False, "Director");
            Assert.That(watch.IsRelevant(_shot.Joints[0].gameObject.AddComponent<Light>()), Is.False, "Non-IK component on a joint");
        }

        [Test]
        public void Watch_SeesANewSolverAndADestroyedTarget()
        {
            TimelinePreviewWatch watch = _shot.CreateWatch();
            FABRIKSolver added = _shot.AddSolver<FABRIKSolver>("Added");

            Assert.That(watch.IsRelevant(added.gameObject), Is.True);
            Assert.That(watch.HasDestroyedObjects(), Is.False);

            Object.DestroyImmediate(_shot.Target.gameObject);

            Assert.That(watch.HasDestroyedObjects(), Is.True);
        }

        [UnityTest]
        public IEnumerator Watch_ReadsRealChangeEventsIncludingUndo()
        {
            const int EventFrames = 5;
            Transform unrelated = _shot.Add("Unrelated").transform;
            TimelinePreviewWatch watch = _shot.CreateWatch();
            bool sawRelevantChange = false;
            ObjectChangeEvents.ObjectChangeEventsHandler onChanges = (ref ObjectChangeEventStream stream) =>
            {
                for (int i = 0; i < stream.length; i++)
                {
                    if (watch.IsRelevant(ref stream, i))
                    {
                        sawRelevantChange = true;
                    }
                }
            };

            ObjectChangeEvents.changesPublished += onChanges;
            try
            {
                Undo.RecordObject(unrelated, "Move Unrelated");
                unrelated.position += Vector3.up;
                Undo.FlushUndoRecordObjects();
                for (int i = 0; i < EventFrames; i++)
                {
                    yield return null;
                }
                Assert.That(sawRelevantChange, Is.False, "Moving an unrelated object");

                Undo.RecordObject(_shot.Target, "Move Target");
                _shot.Target.position += Vector3.up;
                Undo.FlushUndoRecordObjects();
                for (int i = 0; i < EventFrames; i++)
                {
                    yield return null;
                }
                Assert.That(sawRelevantChange, Is.True, "Moving the target");

                sawRelevantChange = false;
                Undo.PerformUndo();
                for (int i = 0; i < EventFrames; i++)
                {
                    yield return null;
                }
                Assert.That(sawRelevantChange, Is.True, "Undoing the target move");
            }
            finally
            {
                ObjectChangeEvents.changesPublished -= onChanges;
            }
        }

        // The same loop as Play mode: reset, animate, solve.
        private List<Quaternion[]> PlayForward()
        {
            TimelinePreviewRig rig = _shot.CreateRig();
            rig.RestartSolvers();

            var frames = new List<Quaternion[]>();
            int frameCount = Mathf.CeilToInt((float)(_shot.Director.duration * FrameRate)) + 1;
            for (int frame = 0; frame < frameCount; frame++)
            {
                if (_shot.Solver.ResetBeforeAnimation)
                {
                    _shot.Solver.ResetToInitialPose();
                }

                _shot.Director.time = frame / FrameRate;
                _shot.Director.Evaluate();
                _shot.Solver.Step((float)(1.0 / FrameRate));
                frames.Add(_shot.ReadRotations());
            }

            rig.WriteStartPose();
            rig.EndSolvers();
            return frames;
        }

        private TimelinePreviewSimulation SimulateAll(TimelinePreviewRig rig)
        {
            var simulation = new TimelinePreviewSimulation(_shot.Director, rig, FrameRate);
            simulation.Advance(double.MaxValue);
            Assert.That(simulation.IsComplete, Is.True);
            return simulation;
        }

        private static void AssertRotations(Quaternion[] expected, Quaternion[] actual, string context)
        {
            for (int i = 0; i < expected.Length; i++)
            {
                float dot = Mathf.Abs(Quaternion.Dot(expected[i], actual[i]));
                Assert.That(dot, Is.EqualTo(1f).Within(Tolerance), $"Joint {i}, {context}.");
            }
        }

        // A planar Jacobian arm whose target moves on a Timeline, in a scene of its own.
        private sealed class Shot : IDisposable
        {
            private const float StartX = 1.8f;
            private const float EndX = -1f;
            private const float Duration = 2f;

            private readonly TimelineAsset _timeline;
            private readonly List<AnimationClip> _clips = new();
            private readonly GameObject _solverObject;

            public Scene Scene { get; }
            public PlayableDirector Director { get; }
            public Transform Target { get; }
            public Transform[] Joints { get; }
            public JacobianIKSolver Solver { get; }
            public AnimationClip Clip => _clips[0];

            public Shot()
            {
                Scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

                Transform root = Add("Root").transform;
                Transform middle = Add("Middle").transform;
                Transform tip = Add("Tip").transform;
                middle.SetParent(root, false);
                middle.localPosition = Vector3.right;
                tip.SetParent(middle, false);
                tip.localPosition = Vector3.right;
                Joints = new[] { root, middle, tip };

                foreach (Transform joint in new[] { root, middle })
                {
                    var hinge = joint.gameObject.AddComponent<HingeIKJoint>();
                    hinge.hingeAxis = Vector3.up;
                    hinge.hingeMinAngle = -180f;
                    hinge.hingeMaxAngle = 180f;
                }

                GameObject targetObject = Add("Target");
                Target = targetObject.transform;
                var animator = targetObject.AddComponent<Animator>();

                Solver = AddSolver<JacobianIKSolver>("Solver");
                _solverObject = Solver.gameObject;
                Solver.Target = Target;
                SetChain(Solver, root, middle, tip);
                FieldInfo orientationMode = typeof(JacobianIKSolver).GetField("orientationMode", BindingFlags.Instance | BindingFlags.NonPublic);
                orientationMode.SetValue(Solver, Enum.ToObject(orientationMode.FieldType, 0));

                _timeline = ScriptableObject.CreateInstance<TimelineAsset>();
                _timeline.editorSettings.frameRate = FrameRate;
                var track = _timeline.CreateTrack<AnimationTrack>(null, "Target");
                var clip = new AnimationClip();
                clip.SetCurve("", typeof(Transform), "localPosition.x", AnimationCurve.Linear(0f, StartX, Duration, EndX));
                clip.SetCurve("", typeof(Transform), "localPosition.y", AnimationCurve.Constant(0f, Duration, 0f));
                clip.SetCurve("", typeof(Transform), "localPosition.z", AnimationCurve.Linear(0f, 0.2f, Duration, 1.4f));
                _clips.Add(clip);
                track.CreateClip(clip);

                GameObject directorObject = Add("Director");
                Director = directorObject.AddComponent<PlayableDirector>();
                Director.playOnAwake = false;
                Director.playableAsset = _timeline;
                Director.SetGenericBinding(track, animator);
                Director.RebuildGraph();
            }

            public float TargetXAt(float time)
            {
                return Mathf.Lerp(StartX, EndX, time / Duration);
            }

            public void LimitSpeed(float maxAngularSpeed)
            {
                foreach (Transform joint in Joints)
                {
                    var hinge = joint.GetComponent<HingeIKJoint>();
                    if (hinge != null)
                    {
                        hinge.limitSpeed = true;
                        hinge.maxAngularSpeed = maxAngularSpeed;
                    }
                }
            }

            // Turns the solver off with a second track, as a shot can on any Timeline.
            public void AnimateSolverOffAt(float time)
            {
                var animator = _solverObject.AddComponent<Animator>();
                var track = _timeline.CreateTrack<AnimationTrack>(null, "Solver");
                var clip = new AnimationClip();
                var keys = new[] { new Keyframe(0f, 1f), new Keyframe(time, 0f), new Keyframe(Duration, 0f) };
                var curve = new AnimationCurve(keys);
                for (int i = 0; i < curve.length; i++)
                {
                    AnimationUtility.SetKeyLeftTangentMode(curve, i, AnimationUtility.TangentMode.Constant);
                    AnimationUtility.SetKeyRightTangentMode(curve, i, AnimationUtility.TangentMode.Constant);
                }
                EditorCurveBinding binding = EditorCurveBinding.FloatCurve("", typeof(JacobianIKSolver), "m_Enabled");
                AnimationUtility.SetEditorCurve(clip, binding, curve);
                _clips.Add(clip);
                track.CreateClip(clip);
                Director.SetGenericBinding(track, animator);
                Director.RebuildGraph();
            }

            public void AnimateWeight()
            {
                var animator = _solverObject.AddComponent<Animator>();
                var track = _timeline.CreateTrack<AnimationTrack>(null, "Weight");
                var clip = new AnimationClip();
                EditorCurveBinding binding = EditorCurveBinding.FloatCurve("", typeof(JacobianIKSolver), "weight");
                AnimationUtility.SetEditorCurve(clip, binding, AnimationCurve.Linear(0f, 1f, Duration, 0f));
                _clips.Add(clip);
                track.CreateClip(clip);
                Director.SetGenericBinding(track, animator);
                Director.RebuildGraph();
            }

            public TimelinePreviewRig CreateRig()
            {
                return new TimelinePreviewRig(new OpenIKSolverBase[] { Solver }, Array.Empty<LegGrounder>());
            }

            public TimelinePreviewWatch CreateWatch()
            {
                return new TimelinePreviewWatch(Director, CreateRig());
            }

            public T AddSolver<T>(string name) where T : OpenIKSolverBase
            {
                return Add(name).AddComponent<T>();
            }

            public GameObject Add(string name)
            {
                var gameObject = new GameObject(name);
                SceneManager.MoveGameObjectToScene(gameObject, Scene);
                return gameObject;
            }

            public static void SetChain(SingleChainSolverBase solver, params Transform[] joints)
            {
                FieldInfo field = typeof(SingleChainSolverBase).GetField("chainJoints", BindingFlags.Instance | BindingFlags.NonPublic);
                field.SetValue(solver, new List<Transform>(joints));
            }

            public Quaternion[] ReadRotations()
            {
                var rotations = new Quaternion[Joints.Length];
                for (int i = 0; i < Joints.Length; i++)
                {
                    rotations[i] = Joints[i].localRotation;
                }

                return rotations;
            }

            public Vector3[] ReadPositions()
            {
                var positions = new Vector3[Joints.Length];
                for (int i = 0; i < Joints.Length; i++)
                {
                    positions[i] = Joints[i].localPosition;
                }

                return positions;
            }

            public void Dispose()
            {
                EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
                Object.DestroyImmediate(_timeline);
                foreach (AnimationClip clip in _clips)
                {
                    Object.DestroyImmediate(clip);
                }
            }
        }
    }
}
