using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.Animations;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.UIElements;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    // Contact curves that the editor creates from animation clips. The clips here move the ankles of a small
    // rig directly, so the moments at which each foot lands and leaves the floor are known.
    public sealed class ContactCurveTests
    {
        private const float AnkleHeight = 0.1f;
        private const float StanceTime = 0.6f;

        // Samples are 1/120 of a second apart.
        private const float TimeTolerance = 0.02f;

        // A model file with one object that moves one meter in one second.
        private const string ModelWithAnimation = @"<?xml version=""1.0"" encoding=""utf-8""?>
<COLLADA xmlns=""http://www.collada.org/2005/11/COLLADASchema"" version=""1.4.1"">
  <asset><unit name=""meter"" meter=""1""/><up_axis>Y_UP</up_axis></asset>
  <library_animations><animation id=""move"">
    <source id=""time""><float_array id=""times"" count=""2"">0 1</float_array><technique_common>
      <accessor source=""#times"" count=""2"" stride=""1""><param name=""TIME"" type=""float""/></accessor></technique_common></source>
    <source id=""value""><float_array id=""values"" count=""2"">0 1</float_array><technique_common>
      <accessor source=""#values"" count=""2"" stride=""1""><param name=""X"" type=""float""/></accessor></technique_common></source>
    <source id=""kind""><Name_array id=""kinds"" count=""2"">LINEAR LINEAR</Name_array><technique_common>
      <accessor source=""#kinds"" count=""2"" stride=""1""><param name=""INTERPOLATION"" type=""Name""/></accessor></technique_common></source>
    <sampler id=""sampler""><input semantic=""INPUT"" source=""#time""/><input semantic=""OUTPUT"" source=""#value""/>
      <input semantic=""INTERPOLATION"" source=""#kind""/></sampler>
    <channel source=""#sampler"" target=""Object/translate.X""/>
  </animation></library_animations>
  <library_visual_scenes><visual_scene id=""Scene"">
    <node id=""Object"" name=""Object""><translate sid=""translate"">0 0 0</translate></node>
  </visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url=""#Scene""/></scene>
</COLLADA>";

        private readonly List<Object> _created = new();
        private readonly List<string> _files = new();
        private GameObject _character;
        private Animator _animator;
        private AnimatorController _controller;
        private LegGrounder _grounder;
        private Transform[] _ankles;

        // Where a foot stands on the floor at a moment of the clip, and its rotation around the up axis.
        private delegate Pose Foot(float time);

        [SetUp]
        public void SetUp()
        {
            _character = new GameObject("Character");
            _created.Add(_character);
            Transform hips = AddBone("Hips", _character.transform, new Vector3(0f, 0.9f, 0f));
            _grounder = _character.AddComponent<LegGrounder>();
            _grounder.Hips = hips;
            _ankles = new[] { AddLeg("Left", hips, -0.1f), AddLeg("Right", hips, 0.1f) };
            _grounder.CalibrateFeet();
            _controller = Track(new AnimatorController());
            _controller.AddLayer("Base");
            _animator = _character.AddComponent<Animator>();
            _animator.runtimeAnimatorController = _controller;
        }

        [TearDown]
        public void TearDown()
        {
            foreach (Object created in _created)
            {
                Object.DestroyImmediate(created);
            }
            _created.Clear();
            foreach (string path in _files)
            {
                AssetDatabase.DeleteAsset(path);
            }
            _files.Clear();
        }

        [Test]
        public void InPlaceWalk_PlantsEachFootFromLandingToLeaving()
        {
            AnimationClip clip = CreateClip(1f, true, time => Walk(time, -0.1f, 0.2f), time => Walk(time, 0.1f, 0.7f));
            AnimationCurve[] curves = CreateCurves(clip);
            AssertContact(curves[0], 0.2f, 0.8f);
            AssertContact(curves[1], 0.7f, 0.3f);
        }

        [Test]
        public void FootThatMovesWithTheFloorAboveIt_LandsWhenItStopsComingDown()
        {
            // In the last 0.1 seconds before it lands, the foot already follows the floor.
            Pose Descend(float time)
            {
                Pose pose = Walk(time, -0.1f, 0.2f);
                float untilLanding = Mathf.Repeat(0.2f - time, 1f);
                if (untilLanding < 0.1f)
                {
                    pose.position.z = 0.3f + untilLanding;
                    pose.position.y = 0.4f * untilLanding;
                }
                return pose;
            }
            AnimationCurve[] curves = CreateCurves(CreateClip(1f, true, Descend, time => Walk(time, 0.1f, 0.7f)));
            AssertContact(curves[0], 0.2f, 0.8f);
        }

        [Test]
        public void RunningFootThatStillDriftsAfterLanding_IsPlantedFromTheLanding()
        {
            // The floor passes at 2.5 meters per second. A foot stands on it for 0.3 seconds, and slides
            // forward over it during the first half of that time, as retargeted clips do.
            Pose Run(float time, float side, float landing)
            {
                float phase = Mathf.Repeat(time - landing, 0.7f);
                float standing = Mathf.Min(phase, 0.3f);
                float sliding = Mathf.Min(standing, 0.15f);
                float slide = 0.8f * (sliding - sliding * sliding / 0.3f);
                var position = new Vector3(side, 0f, 0.375f - 2.5f * standing + slide);
                if (phase > 0.3f)
                {
                    float swing = (phase - 0.3f) / 0.4f;
                    position.y = 0.2f * Mathf.Sin(swing * Mathf.PI);
                    position.z = Mathf.Lerp(position.z, 0.375f, swing);
                }
                return new Pose(position, Quaternion.identity);
            }
            AnimationClip clip = CreateClip(0.7f, true, time => Run(time, -0.1f, 0.2f), time => Run(time, 0.1f, 0.55f));
            AnimationCurve[] curves = CreateCurves(clip);
            AssertContact(curves[0], 0.2f, 0.5f);
            AssertContact(curves[1], 0.55f, 0.15f);
        }

        [Test]
        public void ClipWithRootMotion_PlantsAFootThatStaysInPlaceWhileTheCharacterSpeedsUp()
        {
            float Travel(float time)
            {
                float moving = Mathf.Max(0f, time - 0.4f);
                return 1.5f * moving * moving;
            }
            Pose Left(float time)
            {
                return new Pose(new Vector3(-0.1f, 0f, -Travel(time)), Quaternion.identity);
            }
            Pose Right(float time)
            {
                float step = Mathf.Clamp01((time - 0.5f) / 0.4f);
                float height = 0.15f * Mathf.Sin(step * Mathf.PI);
                return new Pose(new Vector3(0.1f, height, 0.6f * step - Travel(time)), Quaternion.identity);
            }
            AnimationClip clip = CreateClip(1.2f, false, Left, Right);
            EditorCurveBinding rootMotion = EditorCurveBinding.FloatCurve(string.Empty, typeof(Animator), "MotionT.z");
            AnimationUtility.SetEditorCurve(clip, rootMotion, CreateCurve(Travel, clip.length));

            AnimationCurve[] curves = CreateCurves(clip);

            Assert.That(Lowest(curves[0], clip.length), Is.GreaterThan(0.99f));
            AssertContact(curves[1], 0.9f, 0.5f);
            Assert.That(curves[1].Evaluate(0f), Is.EqualTo(1f).Within(1e-3f));
            Assert.That(curves[1].Evaluate(clip.length), Is.EqualTo(1f).Within(1e-3f));
        }

        [Test]
        public void InPlaceTurn_PlantsBothFeetOnTheTurningFloor()
        {
            // The floor turns 120 degrees per second below the character, so its two sides move in opposite
            // directions.
            Pose Turn(float time, float side, float landing)
            {
                Pose walk = Walk(time, 0f, landing);
                Quaternion yaw = Quaternion.Euler(0f, 120f * walk.position.z, 0f);
                Vector3 position = yaw * new Vector3(side, 0f, 0f);
                position.y = walk.position.y;
                return new Pose(position, yaw);
            }
            AnimationClip clip = CreateClip(1f, true, time => Turn(time, -0.25f, 0.2f), time => Turn(time, 0.25f, 0.7f));
            AnimationCurve[] curves = CreateCurves(clip);
            AssertContact(curves[0], 0.2f, 0.8f);
            AssertContact(curves[1], 0.7f, 0.3f);
        }

        [Test]
        public void LowFoot_OnlyStepsWhenItMovesFarEnough()
        {
            // Both feet stay on the floor. The left one slips 5 centimeters and the right one moves 30.
            Pose Left(float time)
            {
                return new Pose(new Vector3(-0.1f, 0f, 0.05f * Mathf.Clamp01((time - 0.5f) / 0.05f)), Quaternion.identity);
            }
            Pose Right(float time)
            {
                return new Pose(new Vector3(0.1f, 0f, 0.3f * Mathf.Clamp01((time - 0.5f) / 0.3f)), Quaternion.identity);
            }
            AnimationCurve[] curves = CreateCurves(CreateClip(1.2f, false, Left, Right));
            Assert.That(Lowest(curves[0], 1.2f), Is.GreaterThan(0.99f));
            AssertContact(curves[1], 0.8f, 0.5f);
        }

        [TestCase(0f, 1f)]
        [TestCase(0.3f, 0f)]
        public void StillFoot_IsPlantedOnlyOnTheFloor(float height, float expected)
        {
            Pose Stand(float side)
            {
                return new Pose(new Vector3(side, height, 0f), Quaternion.identity);
            }
            AnimationCurve[] curves = CreateCurves(CreateClip(1f, true, _ => Stand(-0.1f), _ => Stand(0.1f)));
            foreach (AnimationCurve curve in curves)
            {
                Assert.That(Lowest(curve, 1f), Is.EqualTo(expected).Within(1e-3f));
                Assert.That(ContactCurve.PlantedShare(curve), Is.EqualTo(expected));
            }
        }

        [Test]
        public void CycleOffset_DoesNotMoveTheCurves()
        {
            AnimationClip clip = CreateClip(1f, true, time => Walk(time, -0.1f, 0.2f), time => Walk(time, 0.1f, 0.7f));
            AnimationClipSettings settings = AnimationUtility.GetAnimationClipSettings(clip);
            settings.cycleOffset = 0.3f;
            AnimationUtility.SetAnimationClipSettings(clip, settings);
            AnimationCurve[] curves = CreateCurves(clip);
            AssertContact(curves[0], 0.2f, 0.8f);
            AssertContact(curves[1], 0.7f, 0.3f);
        }

        [Test]
        public void LoopingCurve_ContinuesPastTheLoopPoint()
        {
            // This contact starts so late that the curve is still rising at the loop point.
            AnimationCurve curve = ContactCurve.Create(new List<FootContact> { new FootContact(1f, 1.5f) }, 1f, true);
            Keyframe first = curve[0];
            Keyframe last = curve[curve.length - 1];
            Assert.That(last.time, Is.EqualTo(1f));
            Assert.That(first.value, Is.EqualTo(last.value).Within(1e-4f));
            Assert.That(first.value, Is.InRange(0.1f, 0.95f));
            Assert.That(first.outTangent, Is.EqualTo(last.inTangent).Within(1e-3f));
            Assert.That(first.outTangent, Is.GreaterThan(0f));
        }

        [Test]
        public void ShortGapBetweenContacts_OnlyLowersTheCurve()
        {
            var contacts = new List<FootContact> { new FootContact(-1f, 0.5f), new FootContact(0.6f, 2f) };
            AnimationCurve curve = ContactCurve.Create(contacts, 1f, false);
            Assert.That(Lowest(curve, 1f), Is.InRange(0.1f, 0.5f));
            Assert.That(curve.Evaluate(0f), Is.EqualTo(1f));
            Assert.That(curve.Evaluate(1f), Is.EqualTo(1f));
        }

        [Test]
        public void Clips_ListsEachClipThatMovesTheLegsOnce()
        {
            AnimationClip idle = NewClip("Idle"), walk = NewClip("Walk"), run = NewClip("Run"), turn = NewClip("Turn");
            AnimationClip wave = NewClip("Wave"), lean = NewClip("Lean"), jump = NewClip("Jump"), sprint = NewClip("Sprint");
            AnimatorStateMachine states = _controller.layers[0].stateMachine;
            states.AddState("Idle").motion = idle;
            _controller.AddParameter("Speed", AnimatorControllerParameterType.Float);
            BlendTree tree = Track(new BlendTree());
            tree.blendParameter = "Speed";
            tree.AddChild(idle);
            tree.AddChild(walk);
            tree.AddChild(run);
            AnimatorStateMachine nested = states.AddStateMachine("Moving");
            nested.AddState("Locomotion").motion = tree;
            AnimatorState mirrored = nested.AddState("Turn");
            mirrored.motion = turn;
            mirrored.mirror = true;

            AvatarMask upperBody = Track(new AvatarMask());
            upperBody.transformCount = 2;
            upperBody.SetTransformPath(0, "Hips");
            upperBody.SetTransformActive(0, true);
            upperBody.SetTransformPath(1, "Hips/Left Hip/Left Knee/LeftFoot");
            upperBody.SetTransformActive(1, false);
            AddLayer("Upper body", wave, AnimatorLayerBlendingMode.Override, upperBody);
            AddLayer("Additive", lean, AnimatorLayerBlendingMode.Additive, null);
            AddLayer("Full body", jump, AnimatorLayerBlendingMode.Override, null);
            var overrides = Track(new AnimatorOverrideController(_controller));
            overrides["Run"] = sprint;
            _animator.runtimeAnimatorController = overrides;

            List<ContactClip> clips = ContactClips.Find(_grounder, _animator);

            Assert.That(clips.Select(clip => clip.Clip), Is.EquivalentTo(new[] { idle, walk, sprint, turn, jump }));
            Assert.That(clips.Where(clip => clip.IsMirrored).Select(clip => clip.Clip), Is.EqualTo(new[] { turn }));
        }

        [Test]
        public void ParameterNames_KeepTheLegsOwnNamesAndAvoidTakenOnes()
        {
            _ankles[1].name = "Rig:LeftFoot";
            Assert.That(ContactCurveWriter.ParameterNames(_grounder), Is.EqualTo(new[] { "LeftFootContact", "LeftFootContact2" }));

            _controller.AddParameter("LeftFootContact", AnimatorControllerParameterType.Bool);
            _grounder.Legs[1].contactParameter = "Right Plant";
            Assert.That(ContactCurveWriter.ParameterNames(_grounder), Is.EqualTo(new[] { "LeftFootContact2", "Right Plant" }));
        }

        [Test]
        public void Create_StoresCurvesThatDriveTheLegs()
        {
            AnimationClip clip = CreateClip(1f, true, time => Walk(time, -0.1f, 0.2f), time => Walk(time, 0.1f, 0.7f));
            AnimationClip idle = NewClip("Idle");
            _controller.AddMotion(clip);
            AnimatorState idleState = _controller.AddMotion(idle);
            _grounder.ContactSource = ContactSource.ContactCurves;
            Assert.That(ContactCurveWriter.Problem(_grounder), Is.Null);
            Assert.That(ContactCurveWriter.MissingParameter(_grounder), Does.StartWith("Leg 1 "));

            ContactCurveWriter.Create(_grounder, new[] { clip });

            string[] parameters = { "LeftFootContact", "RightFootContact" };
            Assert.That(ContactCurveWriter.MissingParameter(_grounder), Is.Null);
            Assert.That(_grounder.Legs.Select(leg => leg.contactParameter), Is.EqualTo(parameters));
            Assert.That(new ContactClip(clip).HasCurves(parameters), Is.True);
            Assert.That(new ContactClip(idle).HasCurves(parameters), Is.False);

            // At 0.5 seconds the left foot stands and the right one swings.
            _animator.Rebind();
            _animator.Update(0f);
            _animator.Update(0.5f);
            _grounder.Step(1f / 60f);
            Assert.That(_grounder.Legs[0].ContactWeight, Is.EqualTo(1f).Within(1e-3f));
            Assert.That(_grounder.Legs[1].ContactWeight, Is.EqualTo(0f).Within(1e-3f));

            // A clip without curves leaves the parameters at -1, so the legs use their sole height.
            _animator.Play(idleState.nameHash, 0, 0f);
            _animator.Update(0f);
            Assert.That(_animator.GetFloat(parameters[1]), Is.EqualTo(-1f));
        }

        [Test]
        public void Create_ReplacesItsOwnCurvesAndCanBeUndone()
        {
            AnimationClip clip = CreateClip(1f, true, time => Walk(time, -0.1f, 0.2f), time => Walk(time, 0.1f, 0.7f));
            _controller.AddMotion(clip);
            int curves = AnimationUtility.GetCurveBindings(clip).Length;
            ContactCurveWriter.Create(_grounder, new[] { clip });
            ContactCurveWriter.Create(_grounder, new[] { clip });
            Assert.That(AnimationUtility.GetCurveBindings(clip).Length, Is.EqualTo(curves + 2));
            Assert.That(_controller.parameters.Length, Is.EqualTo(2));

            Undo.PerformUndo();
            Undo.PerformUndo();

            Assert.That(AnimationUtility.GetCurveBindings(clip).Length, Is.EqualTo(curves));
            Assert.That(_controller.parameters, Is.Empty);
            Assert.That(_grounder.Legs[0].contactParameter, Is.Empty);
        }

        [Test]
        public void Create_GivesAPoseClipOneKeyAndKeepsItsLength()
        {
            AnimationClip pose = CreateClip(0f, false, _ => Stand(-0.1f), _ => Stand(0.1f));
            Assert.That(pose.length, Is.Zero);

            ContactCurveWriter.Create(_grounder, new[] { pose });

            Assert.That(pose.length, Is.Zero);
            AnimationCurve curve = AnimationUtility.GetEditorCurve(pose, ContactClips.Binding("LeftFootContact"));
            Assert.That(curve.keys.Select(key => key.value), Is.EqualTo(new[] { 1f }));
        }

        [Test]
        public void Create_StoresCurvesInModelFilesWithDefaultSettings()
        {
            string[] paths = { CreateModelFile(), CreateModelFile() };
            string[] clipNames = paths.Select(path => LoadClips(path).Single().name).ToArray();

            ContactCurveWriter.Create(_grounder, paths.SelectMany(LoadClips).ToList());

            Assert.That(LastValue(paths[0], clipNames[0], "LeftFootContact"), Is.EqualTo(1f).Within(1e-3f));
            Assert.That(LastValue(paths[1], clipNames[1], "LeftFootContact"), Is.EqualTo(1f).Within(1e-3f));
        }

        [Test]
        public void Create_KeepsTheOtherCurvesInAModelFile()
        {
            string path = CreateModelFile();
            var importer = (ModelImporter)AssetImporter.GetAtPath(path);
            ModelImporterClipAnimation walk = importer.defaultClipAnimations[0];
            walk.name = "Walk";
            walk.curves = new[] { new ClipAnimationInfoCurve { name = "Speed", curve = AnimationCurve.Linear(0f, 2f, 1f, 5f) } };
            ModelImporterClipAnimation run = importer.defaultClipAnimations[0];
            run.name = "Run";
            importer.clipAnimations = new[] { walk, run };
            importer.SaveAndReimport();

            ContactCurveWriter.Create(_grounder, LoadClips(path));
            ContactCurveWriter.Create(_grounder, LoadClips(path).FindAll(clip => clip.name == "Walk"));

            Assert.That(LastValue(path, "Walk", "Speed"), Is.EqualTo(5f).Within(1e-3f));
            Assert.That(LastValue(path, "Walk", "LeftFootContact"), Is.EqualTo(1f).Within(1e-3f));
            Assert.That(LastValue(path, "Run", "LeftFootContact"), Is.EqualTo(1f).Within(1e-3f));
        }

        [Test]
        public void Create_ReplacesEveryCurveWithTheSameNameInAModelFile()
        {
            string path = CreateModelFile();
            var importer = (ModelImporter)AssetImporter.GetAtPath(path);
            ModelImporterClipAnimation walk = importer.defaultClipAnimations[0];
            var old = new ClipAnimationInfoCurve { name = "LeftFootContact", curve = AnimationCurve.Linear(0f, 5f, 1f, 5f) };
            walk.curves = new[] { old, old };
            importer.clipAnimations = new[] { walk };
            importer.SaveAndReimport();

            ContactCurveWriter.Create(_grounder, LoadClips(path));

            using var serialized = new SerializedObject(importer);
            SerializedProperty curves = serialized.FindProperty("m_ClipAnimations.Array.data[0].curves");
            var names = new List<string>();
            for (int i = 0; i < curves.arraySize; i++)
            {
                names.Add(curves.GetArrayElementAtIndex(i).FindPropertyRelative("name").stringValue);
            }
            Assert.That(names, Is.EqualTo(new[] { "LeftFootContact", "RightFootContact" }));
        }

        [Test]
        public void Create_CorrectsTheDefaultValueOfExistingParameters()
        {
            // Unity gives a new float parameter the value 0, and a clip without a curve would then lift the foot.
            _controller.AddParameter("LeftPlant", AnimatorControllerParameterType.Float);
            _grounder.Legs[0].contactParameter = "LeftPlant";

            ContactCurveWriter.Create(_grounder, new[] { NewClip("Walk") });

            Assert.That(_controller.parameters.Select(p => p.name), Is.EqualTo(new[] { "LeftPlant", "RightFootContact" }));
            Assert.That(_controller.parameters.Select(p => p.defaultFloat), Is.All.EqualTo(-1f));
            Undo.PerformUndo();
            Assert.That(_controller.parameters.Single().defaultFloat, Is.Zero);
        }

        [Test]
        public void Problem_NamesWhatIsMissing()
        {
            _controller.hideFlags = HideFlags.NotEditable;
            Assert.That(ContactCurveWriter.Problem(_grounder), Does.Contain("read-only"));
            _controller.hideFlags = HideFlags.None;
            foreach (LegGrounder.Leg leg in _grounder.Legs)
            {
                leg.IsCalibrated = false;
            }
            Assert.That(ContactCurveWriter.Problem(_grounder), Is.EqualTo("Calibrate the feet first."));
            _animator.runtimeAnimatorController = null;
            Assert.That(ContactCurveWriter.Problem(_grounder), Does.Contain("Animator Controller"));
            Object.DestroyImmediate(_animator);
            Assert.That(ContactCurveWriter.Problem(_grounder), Does.Contain("needs an Animator"));
            _grounder.Legs[0].solver.Target = null;
            Assert.That(ContactCurveWriter.Problem(_grounder), Does.StartWith("Leg 1"));
        }

        [UnityTest]
        public IEnumerator Inspector_NamesTheMissingContactSetup()
        {
            _grounder.ContactSource = ContactSource.ContactCurves;
            var notes = new List<string>[4];
            var canCreate = new bool[4];
            void Read(VisualElement inspector, int step)
            {
                notes[step] = InspectorRenderer.VisibleNotes(inspector);
                List<Button> buttons = inspector.Query<Button>().ToList();
                canCreate[step] = buttons.Find(button => button.text == "Create Contact Curves").enabledSelf;
            }

            Transform target = _grounder.Legs[0].solver.Target;
            _grounder.Legs[0].solver.Target = null;
            yield return InspectorRenderer.Render(_grounder, inspector => Read(inspector, 0));
            _grounder.Legs[0].solver.Target = target;
            _animator.runtimeAnimatorController = null;
            yield return InspectorRenderer.Render(_grounder, inspector => Read(inspector, 1));
            _animator.runtimeAnimatorController = _controller;
            yield return InspectorRenderer.Render(_grounder, inspector => Read(inspector, 2));
            ContactCurveWriter.Create(_grounder, new[] { NewClip("Idle") });
            yield return InspectorRenderer.Render(_grounder, inspector => Read(inspector, 3));

            Assert.That(notes.Select(shown => shown.Count), Is.EqualTo(new[] { 1, 1, 1, 0 }));
            Assert.That(notes[0][0], Does.Contain("Target"));
            Assert.That(notes[1][0], Does.Contain("Animator Controller"));
            Assert.That(notes[2][0], Does.Contain("Contact Parameter"));
            Assert.That(canCreate, Is.EqualTo(new[] { false, false, true, true }));
        }

        [UnityTest]
        public IEnumerator Window_CreatesCurvesInTheChosenClips()
        {
            AnimationClip walk = CreateClip(1f, true, time => Walk(time, -0.1f, 0.2f), time => Walk(time, 0.1f, 0.7f));
            walk.name = "Walk";
            AnimationClip turn = NewClip("Turn");
            _controller.AddMotion(walk);
            _controller.AddMotion(turn).mirror = true;
            ContactCurvesWindow.Open(_grounder);
            ContactCurvesWindow window = EditorWindow.GetWindow<ContactCurvesWindow>();
            try
            {
                yield return InspectorRenderer.Show(window);
                List<Toggle> toggles = window.rootVisualElement.Query<Toggle>().ToList();
                Assert.That(toggles.Select(toggle => toggle.text), Is.EqualTo(new[] { "Walk", "Turn" }));
                Assert.That(toggles.Select(toggle => toggle.value), Is.EqualTo(new[] { true, false }));
                Assert.That(toggles[1].enabledSelf, Is.False);

                InspectorRenderer.Press(window.rootVisualElement.Query<Button>().Last());
                yield return InspectorRenderer.Show(window);

                string[] parameters = { "LeftFootContact", "RightFootContact" };
                Assert.That(new ContactClip(walk).HasCurves(parameters), Is.True);
                Assert.That(new ContactClip(turn).HasCurves(parameters), Is.False);
                List<string> notes = window.rootVisualElement.Query<Label>().ToList().ConvertAll(label => label.text);
                Assert.That(notes, Has.Some.StartsWith("Planted "));
            }
            finally
            {
                window.Close();
            }
        }

        [UnityTest]
        public IEnumerator Window_ChecksTheSetupAgainBeforeItCreatesCurves()
        {
            AnimationClip walk = NewClip("Walk");
            _controller.AddMotion(walk);
            _controller.AddMotion(NewClip("Idle"));
            ContactCurvesWindow.Open(_grounder);
            ContactCurvesWindow window = EditorWindow.GetWindow<ContactCurvesWindow>();
            try
            {
                yield return InspectorRenderer.Show(window);
                Object.DestroyImmediate(walk);
                InspectorRenderer.Press(window.rootVisualElement.Query<Button>().Last());
                yield return InspectorRenderer.Show(window);
                Assert.That(ContactCurveWriter.MissingParameter(_grounder), Is.Null, "The other clip must still get its curves.");

                _animator.runtimeAnimatorController = null;
                InspectorRenderer.Press(window.rootVisualElement.Query<Button>().Last());
                yield return InspectorRenderer.Show(window);
                Assert.That(InspectorRenderer.VisibleNotes(window.rootVisualElement).Single(), Does.Contain("Animator Controller"));
            }
            finally
            {
                window.Close();
            }
        }

        private AnimationCurve[] CreateCurves(AnimationClip clip)
        {
            SoleMotion motion = SoleMotion.Sample(_grounder, _animator, clip);
            var contacts = new FootContacts(motion);
            var curves = new AnimationCurve[2];
            for (int leg = 0; leg < 2; leg++)
            {
                curves[leg] = ContactCurve.Create(contacts.Find(leg), motion.Length, motion.Loops);
            }
            return curves;
        }

        // The curve reaches 0.9 as the foot lands and falls through 0.5 as it leaves.
        private static void AssertContact(AnimationCurve curve, float landing, float leaving)
        {
            Assert.That(TimeAt(curve, 0.9f, true), Is.EqualTo(landing).Within(TimeTolerance));
            Assert.That(TimeAt(curve, 0.5f, false), Is.EqualTo(leaving).Within(TimeTolerance));
            Assert.That(Lowest(curve, curve[curve.length - 1].time), Is.EqualTo(0f).Within(1e-3f));
        }

        private static float TimeAt(AnimationCurve curve, float value, bool rising)
        {
            float length = curve[curve.length - 1].time;
            const int steps = 1000;
            for (int i = 1; i <= steps; i++)
            {
                float before = curve.Evaluate(length * (i - 1) / steps);
                float after = curve.Evaluate(length * i / steps);
                bool passes = rising ? before < value && after >= value : before >= value && after < value;
                if (passes)
                {
                    return length * i / steps;
                }
            }
            return float.NaN;
        }

        private static float Lowest(AnimationCurve curve, float length)
        {
            float lowest = float.PositiveInfinity;
            for (int i = 0; i <= 200; i++)
            {
                lowest = Mathf.Min(lowest, curve.Evaluate(length * i / 200f));
            }
            return lowest;
        }

        // A foot of an in-place walk that takes one second per cycle. The floor carries it back from its
        // landing until it leaves, and then it swings forward.
        private static Pose Walk(float time, float side, float landing)
        {
            float phase = Mathf.Repeat(time - landing, 1f);
            var position = new Vector3(side, 0f, 0.3f - phase);
            if (phase > StanceTime)
            {
                float swing = (phase - StanceTime) / (1f - StanceTime);
                position.y = 0.15f * Mathf.Sin(swing * Mathf.PI);
                position.z = Mathf.Lerp(0.3f - StanceTime, 0.3f, swing);
            }
            return new Pose(position, Quaternion.identity);
        }

        private static Pose Stand(float side)
        {
            return new Pose(new Vector3(side, 0f, 0f), Quaternion.identity);
        }

        private AnimationClip CreateClip(float length, bool loops, Foot left, Foot right)
        {
            AnimationClip clip = NewClip("Clip");
            Foot[] feet = { left, right };
            for (int leg = 0; leg < 2; leg++)
            {
                Foot foot = feet[leg];
                Vector3 knee = _ankles[leg].parent.position;
                string path = AnimationUtility.CalculateTransformPath(_ankles[leg], _character.transform);
                SetCurve(clip, path, "m_LocalPosition.x", time => foot(time).position.x - knee.x, length);
                SetCurve(clip, path, "m_LocalPosition.y", time => foot(time).position.y + AnkleHeight - knee.y, length);
                SetCurve(clip, path, "m_LocalPosition.z", time => foot(time).position.z - knee.z, length);
                SetCurve(clip, path, "m_LocalRotation.x", _ => 0f, length);
                SetCurve(clip, path, "m_LocalRotation.y", time => foot(time).rotation.y, length);
                SetCurve(clip, path, "m_LocalRotation.z", _ => 0f, length);
                SetCurve(clip, path, "m_LocalRotation.w", time => foot(time).rotation.w, length);
            }
            AnimationClipSettings settings = AnimationUtility.GetAnimationClipSettings(clip);
            settings.loopTime = loops;
            AnimationUtility.SetAnimationClipSettings(clip, settings);
            return clip;
        }

        private static void SetCurve(AnimationClip clip, string path, string property, Func<float, float> value, float length)
        {
            EditorCurveBinding binding = EditorCurveBinding.FloatCurve(path, typeof(Transform), property);
            AnimationUtility.SetEditorCurve(clip, binding, CreateCurve(value, length));
        }

        // Straight lines between keys that are 1/100 of a second apart. Without a length, there is one key.
        private static AnimationCurve CreateCurve(Func<float, float> value, float length)
        {
            var keys = new Keyframe[Mathf.RoundToInt(length * 100f) + 1];
            float interval = length / Mathf.Max(keys.Length - 1, 1);
            for (int i = 0; i < keys.Length; i++)
            {
                keys[i] = new Keyframe(i * interval, value(i * interval));
            }
            for (int i = 1; i < keys.Length; i++)
            {
                float slope = (keys[i].value - keys[i - 1].value) / interval;
                keys[i - 1].outTangent = slope;
                keys[i].inTangent = slope;
            }
            return new AnimationCurve(keys);
        }

        // Its clip does not move the character, so both feet stand still on the floor.
        private string CreateModelFile()
        {
            string path = AssetDatabase.GenerateUniqueAssetPath("Assets/OpenIKContactCurveTest.dae");
            File.WriteAllText(path, ModelWithAnimation);
            AssetDatabase.ImportAsset(path);
            _files.Add(path);
            return path;
        }

        private static List<AnimationClip> LoadClips(string path)
        {
            IEnumerable<AnimationClip> clips = AssetDatabase.LoadAllAssetsAtPath(path).OfType<AnimationClip>();
            return clips.Where(clip => !clip.name.StartsWith("__preview")).ToList();
        }

        // The value of the last key, or NaN when the clip has no such curve.
        private static float LastValue(string path, string clipName, string parameter)
        {
            AnimationClip clip = LoadClips(path).Single(candidate => candidate.name == clipName);
            AnimationCurve curve = AnimationUtility.GetEditorCurve(clip, ContactClips.Binding(parameter));
            return curve == null || curve.length == 0 ? float.NaN : curve[curve.length - 1].value;
        }

        private AnimationClip NewClip(string name)
        {
            return Track(new AnimationClip { name = name });
        }

        private T Track<T>(T created) where T : Object
        {
            _created.Add(created);
            return created;
        }

        private void AddLayer(string name, AnimationClip clip, AnimatorLayerBlendingMode blending, AvatarMask mask)
        {
            var machine = Track(new AnimatorStateMachine());
            machine.AddState(clip.name).motion = clip;
            _controller.AddLayer(new AnimatorControllerLayer
            {
                name = name,
                stateMachine = machine,
                blendingMode = blending,
                avatarMask = mask,
                defaultWeight = 1f
            });
        }

        private static Transform AddBone(string name, Transform parent, Vector3 position)
        {
            Transform bone = new GameObject(name).transform;
            bone.SetParent(parent, false);
            bone.localPosition = position;
            return bone;
        }

        private Transform AddLeg(string side, Transform hips, float x)
        {
            Transform hip = AddBone(side + " Hip", hips, new Vector3(x, 0f, 0f));
            Transform knee = AddBone(side + " Knee", hip, new Vector3(0f, -0.4f, 0.02f));
            Transform ankle = AddBone(side + "Foot", knee, new Vector3(0f, -0.4f, -0.02f));
            Transform target = AddBone(side + " Target", _character.transform, ankle.position);
            var solver = target.gameObject.AddComponent<TwoBoneIKSolver>();
            solver.Target = target;
            using (var serialized = new SerializedObject(solver))
            {
                SerializedProperty joints = serialized.FindProperty("chainJoints");
                joints.arraySize = 3;
                joints.GetArrayElementAtIndex(0).objectReferenceValue = hip;
                joints.GetArrayElementAtIndex(1).objectReferenceValue = knee;
                joints.GetArrayElementAtIndex(2).objectReferenceValue = ankle;
                serialized.ApplyModifiedPropertiesWithoutUndo();
            }
            _grounder.AddLeg(solver);
            return ankle;
        }
    }
}
