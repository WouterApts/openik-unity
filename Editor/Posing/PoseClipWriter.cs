using System.Collections.Generic;
using System.Linq;
using System.Text.RegularExpressions;
using UnityEditor;
using UnityEngine;

namespace OpenIK.Editor
{
    // Writes a rig's current pose into a one-frame AnimationClip. A Humanoid rig stores its body as
    // muscle curves, because a Humanoid Animator ignores rotation curves on its body bones. Other
    // transforms, such as a weapon pivot, get local position and rotation curves.
    internal static class PoseClipWriter
    {
        // HumanTrait names finger muscles "Left Thumb 1 Stretched", but clips name them "LeftHand.Thumb.1 Stretched".
        private static readonly Regex FingerMuscle = new(@"^(Left|Right) (Thumb|Index|Middle|Ring|Little) (.+)$");

        internal static string MuscleAttribute(string muscle)
        {
            Match match = FingerMuscle.Match(muscle);
            return match.Success ? $"{match.Groups[1].Value}Hand.{match.Groups[2].Value}.{match.Groups[3].Value}" : muscle;
        }

        // Reads the current pose as curve values. For a Humanoid rig, this is every muscle plus the body
        // position and rotation. Transforms that are not Humanoid body bones get local pose values.
        internal static Dictionary<EditorCurveBinding, float> Sample(Animator animator, IEnumerable<Transform> transforms)
        {
            var values = new Dictionary<EditorCurveBinding, float>();
            Transform root = animator.transform;
            var bodyBones = new HashSet<Transform>();
            if (animator.isHuman && animator.avatar != null)
            {
                using var handler = new HumanPoseHandler(animator.avatar, root);
                var pose = new HumanPose();
                handler.GetHumanPose(ref pose);
                Add(values, "", typeof(Animator), "RootT", pose.bodyPosition);
                Add(values, "", typeof(Animator), "RootQ", pose.bodyRotation);
                for (int i = 0; i < pose.muscles.Length; i++)
                {
                    string attribute = MuscleAttribute(HumanTrait.MuscleName[i]);
                    values[EditorCurveBinding.FloatCurve("", typeof(Animator), attribute)] = pose.muscles[i];
                }
                for (var bone = HumanBodyBones.Hips; bone < HumanBodyBones.LastBone; bone++)
                {
                    Transform boneTransform = animator.GetBoneTransform(bone);
                    if (boneTransform != null)
                    {
                        bodyBones.Add(boneTransform);
                    }
                }
            }

            foreach (Transform t in transforms)
            {
                bool skip = t == null || t == root || bodyBones.Contains(t) || !t.IsChildOf(root);
                if (skip)
                {
                    continue;
                }
                string path = AnimationUtility.CalculateTransformPath(t, root);
                Add(values, path, typeof(Transform), "m_LocalPosition", t.localPosition);
                Add(values, path, typeof(Transform), "m_LocalRotation", t.localRotation);
            }
            return values;
        }

        // Saves the pose to path. Saving over an existing clip replaces only its curves, so Animator states
        // that use it keep their reference, and a clip with an additive reference pose keeps it.
        internal static AnimationClip Save(string path, Dictionary<EditorCurveBinding, float> pose)
        {
            var clip = AssetDatabase.LoadAssetAtPath<AnimationClip>(path);
            bool created = clip == null;
            if (created)
            {
                clip = new AnimationClip();
            }
            else
            {
                clip.ClearCurves();
            }

            SetCurves(clip, pose);
            if (created)
            {
                AssetDatabase.CreateAsset(clip, path);
            }

            AnimationClipSettings settings = AnimationUtility.GetAnimationClipSettings(clip);
            settings.loopTime = true;
            AnimationUtility.SetAnimationClipSettings(clip, settings);
            EditorUtility.SetDirty(clip);
            AssetDatabase.SaveAssetIfDirty(clip);
            return clip;
        }

        private static void SetCurves(AnimationClip clip, Dictionary<EditorCurveBinding, float> values)
        {
            // Two equal keys one frame apart give the clip a length, so it plays like any other state.
            float end = 1f / clip.frameRate;
            EditorCurveBinding[] bindings = values.Keys.ToArray();
            AnimationCurve[] curves = bindings.Select(binding => AnimationCurve.Constant(0f, end, values[binding])).ToArray();
            AnimationUtility.SetEditorCurves(clip, bindings, curves);
        }

        private static void Add(Dictionary<EditorCurveBinding, float> values, string path, System.Type type, string property, Vector3 value)
        {
            values[EditorCurveBinding.FloatCurve(path, type, property + ".x")] = value.x;
            values[EditorCurveBinding.FloatCurve(path, type, property + ".y")] = value.y;
            values[EditorCurveBinding.FloatCurve(path, type, property + ".z")] = value.z;
        }

        private static void Add(Dictionary<EditorCurveBinding, float> values, string path, System.Type type, string property, Quaternion value)
        {
            values[EditorCurveBinding.FloatCurve(path, type, property + ".x")] = value.x;
            values[EditorCurveBinding.FloatCurve(path, type, property + ".y")] = value.y;
            values[EditorCurveBinding.FloatCurve(path, type, property + ".z")] = value.z;
            values[EditorCurveBinding.FloatCurve(path, type, property + ".w")] = value.w;
        }
    }
}
