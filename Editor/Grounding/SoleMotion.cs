using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Animations;
using UnityEngine.Playables;

namespace OpenIK.Editor
{
    // Where the soles of a character are during one clip. Positions are in leg lengths from where Root starts
    // the clip, so y is the height above the floor. Velocities are in leg lengths per second.
    internal sealed class SoleMotion
    {
        private const float SamplesPerSecond = 120f;

        // In seconds.
        internal readonly float Length;
        internal readonly float Interval;

        // The sample after the last one is the first one again.
        internal readonly bool Loops;

        internal readonly int SampleCount;

        // The center line of every sole from heel to toe tip, as [sample, leg, point], and the character's own
        // position, which only changes in a clip with root motion. A looping clip has one more sample at each
        // end, so every sample has a neighbor on both sides.
        private readonly Vector3[,,] _soles;
        private readonly Vector3[] _character;
        private readonly int _first;

        internal int LegCount => _soles.GetLength(1);
        internal int PointCount => _soles.GetLength(2);

        private SoleMotion(AnimationClip clip, bool loops, int legs)
        {
            Length = Mathf.Max(clip.length, 1f / SamplesPerSecond);
            Loops = loops;
            int intervals = Mathf.Max(2, Mathf.RoundToInt(Length * SamplesPerSecond));
            Interval = Length / intervals;
            SampleCount = loops ? intervals : intervals + 1;
            _first = loops ? 1 : 0;
            int recorded = SampleCount + 2 * _first;
            _soles = new Vector3[recorded, legs, LegGrounder.SoleLengthSamples];
            _character = new Vector3[recorded];
        }

        // Plays the clip on a hidden copy of the character's bones, so the character itself does not move.
        internal static SoleMotion Sample(LegGrounder grounder, Animator animator, AnimationClip clip)
        {
            var copies = new Dictionary<Transform, Transform>();
            Transform skeleton = CopyBones(animator.transform, null, copies);
            PlayableGraph graph = PlayableGraph.Create("OpenIK sole motion");
            try
            {
                var copy = skeleton.gameObject.AddComponent<Animator>();
                copy.avatar = animator.avatar;
                copy.applyRootMotion = true;
                copy.cullingMode = AnimatorCullingMode.AlwaysAnimate;

                graph.SetTimeUpdateMode(DirectorUpdateMode.Manual);
                AnimationClipPlayable playable = AnimationClipPlayable.Create(graph, clip);
                playable.SetApplyFootIK(false);
                AnimationPlayableOutput.Create(graph, "Pose", copy).SetSourcePlayable(playable);
                graph.Play();

                AnimationClipSettings settings = AnimationUtility.GetAnimationClipSettings(clip);
                var motion = new SoleMotion(clip, settings.loopTime, grounder.Legs.Count);
                if (motion.Loops)
                {
                    // A looping clip starts playing at its Cycle Offset, and its curves shift along.
                    float firstSample = -settings.cycleOffset * motion.Length - motion.Interval;
                    playable.SetTime(Mathf.Repeat(firstSample, motion.Length));
                }
                graph.Evaluate(0f);

                // The jump to the first sample can move the copy, so place it after that.
                skeleton.SetPositionAndRotation(animator.transform.position, animator.transform.rotation);
                skeleton.localScale = animator.transform.lossyScale;
                motion.Record(grounder, skeleton, CopyFeet(grounder, copies), graph);
                return motion;
            }
            finally
            {
                graph.Destroy();
                Object.DestroyImmediate(skeleton.gameObject);
            }
        }

        internal Vector3 Position(int sample, int leg, int point)
        {
            return _soles[_first + sample, leg, point];
        }

        internal Vector3 Velocity(int sample, int leg, int point)
        {
            float seconds = FindNeighbors(sample, out int before, out int after);
            return (_soles[after, leg, point] - _soles[before, leg, point]) / seconds;
        }

        internal Vector3 CharacterPosition(int sample)
        {
            return _character[_first + sample];
        }

        internal Vector3 CharacterVelocity(int sample)
        {
            float seconds = FindNeighbors(sample, out int before, out int after);
            return (_character[after] - _character[before]) / seconds;
        }

        private float FindNeighbors(int sample, out int before, out int after)
        {
            before = Mathf.Max(_first + sample - 1, 0);
            after = Mathf.Min(_first + sample + 1, _character.Length - 1);
            return (after - before) * Interval;
        }

        private void Record(LegGrounder grounder, Transform skeleton, List<LegGrounder.Leg> feet, PlayableGraph graph)
        {
            Transform root = grounder.Root != null ? grounder.Root : grounder.transform;
            Matrix4x4 toLegLengths = Matrix4x4.TRS(root.position, root.rotation, Vector3.one * AverageLegLength(grounder)).inverse;
            for (int i = 0; i < _character.Length; i++)
            {
                _character[i] = toLegLengths.MultiplyPoint3x4(skeleton.position);
                for (int leg = 0; leg < feet.Count; leg++)
                {
                    LegGrounder.Leg foot = feet[leg];
                    LegGrounder.UpdateSoleGeometry(foot);
                    foot.Ankle.GetPositionAndRotation(out Vector3 ankle, out Quaternion rotation);
                    for (int point = 0; point < foot.Sole.Length; point++)
                    {
                        Vector3 position = ankle + rotation * foot.Sole[point];
                        _soles[i, leg, point] = toLegLengths.MultiplyPoint3x4(position);
                    }
                }
                graph.Evaluate(Interval);
            }
        }

        // Copies a transform and everything below it, without their other components.
        private static Transform CopyBones(Transform source, Transform parent, Dictionary<Transform, Transform> copies)
        {
            // Objects created with these flags do not mark the open scene as changed.
            Transform copy = EditorUtility.CreateGameObjectWithHideFlags(source.name, HideFlags.HideAndDontSave).transform;
            copy.SetParent(parent, false);
            copy.SetLocalPositionAndRotation(source.localPosition, source.localRotation);
            copy.localScale = source.localScale;
            copies.Add(source, copy);
            foreach (Transform child in source)
            {
                CopyBones(child, copy, copies);
            }
            return copy;
        }

        // The calibrated feet of the grounder, on the copied bones.
        private static List<LegGrounder.Leg> CopyFeet(LegGrounder grounder, Dictionary<Transform, Transform> copies)
        {
            var feet = new List<LegGrounder.Leg>();
            foreach (LegGrounder.Leg leg in grounder.Legs)
            {
                var foot = new LegGrounder.Leg
                {
                    Ankle = copies[leg.LastJoint],
                    ankleHeight = leg.ankleHeight,
                    heelLength = leg.heelLength,
                    toeLength = leg.toeLength,
                    width = 0f,
                    footRotation = leg.footRotation,
                    CalibratedToeHinge = leg.CalibratedToeHinge,
                    ToeRest = leg.ToeRest
                };
                if (leg.toes != null)
                {
                    foot.toes = copies[leg.toes];
                }
                feet.Add(foot);
            }
            return feet;
        }

        private static float AverageLegLength(LegGrounder grounder)
        {
            float total = 0f;
            foreach (LegGrounder.Leg leg in grounder.Legs)
            {
                IReadOnlyList<Transform> joints = leg.solver.ChainJoints;
                for (int i = 1; i < joints.Count; i++)
                {
                    total += Vector3.Distance(joints[i - 1].position, joints[i].position);
                }
            }
            return total / grounder.Legs.Count;
        }
    }
}
