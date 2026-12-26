using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.Animations;
using UnityEngine;
using Object = UnityEngine.Object;

namespace OpenIK.Editor
{
    // A clip that an Animator can play on the legs.
    internal sealed class ContactClip
    {
        internal readonly AnimationClip Clip;

        // A mirrored state swaps the feet of its clip, but not the curves.
        internal bool IsMirrored;

        internal ContactClip(AnimationClip clip)
        {
            Clip = clip;
        }

        // True when the clip has a curve for every one of these Animator parameters.
        internal bool HasCurves(IEnumerable<string> parameters)
        {
            EditorCurveBinding[] bindings = AnimationUtility.GetCurveBindings(Clip);
            foreach (string parameter in parameters)
            {
                bool hasCurve = Array.Exists(bindings, binding => binding == ContactClips.Binding(parameter));
                if (!hasCurve)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // Finds the clips of an Animator Controller that need contact curves.
    internal static class ContactClips
    {
        // The curve that drives an Animator parameter.
        internal static EditorCurveBinding Binding(string parameter)
        {
            return EditorCurveBinding.FloatCurve(string.Empty, typeof(Animator), parameter);
        }

        // True for a clip or controller that cannot be changed, such as one in an installed package.
        internal static bool IsReadOnly(Object asset)
        {
            string path = AssetDatabase.GetAssetPath(asset);
            // A clip inside a model file cannot change itself, but the file's import settings can.
            bool isInModel = AssetImporter.GetAtPath(path) as ModelImporter != null;
            bool isLocked = !isInModel && (asset.hideFlags & HideFlags.NotEditable) != 0;
            bool isFile = !string.IsNullOrEmpty(path);
            return isLocked || (isFile && !AssetDatabase.IsOpenForEdit(path));
        }

        // The controller that holds the parameters. An override controller only replaces clips.
        internal static AnimatorController FindController(Animator animator)
        {
            RuntimeAnimatorController controller = animator.runtimeAnimatorController;
            while (controller as AnimatorOverrideController != null)
            {
                controller = ((AnimatorOverrideController)controller).runtimeAnimatorController;
            }
            return controller as AnimatorController;
        }

        // Lists every clip once. Layers that leave the legs alone, such as an upper body layer, are skipped,
        // because the curves of the layers below still apply there.
        internal static List<ContactClip> Find(LegGrounder grounder, Animator animator)
        {
            var clips = new List<ContactClip>();
            AnimatorController controller = FindController(animator);
            AnimatorControllerLayer[] layers = controller.layers;
            for (int i = 0; i < layers.Length; i++)
            {
                bool movesLegs = i == 0 || MovesLegs(layers[i], grounder, animator);
                if (!movesLegs)
                {
                    continue;
                }
                AnimatorControllerLayer states = layers[i];
                if (states.syncedLayerIndex >= 0)
                {
                    states = layers[states.syncedLayerIndex];
                }
                AddStates(states.stateMachine, controller, i, clips);
            }
            ApplyOverrides(clips, animator.runtimeAnimatorController as AnimatorOverrideController);
            return clips;
        }

        private static bool MovesLegs(AnimatorControllerLayer layer, LegGrounder grounder, Animator animator)
        {
            if (layer.blendingMode == AnimatorLayerBlendingMode.Additive)
            {
                return false;
            }
            AvatarMask mask = layer.avatarMask;
            if (mask == null)
            {
                return true;
            }
            bool isHumanoid = animator.avatar != null && animator.avatar.isHuman;
            if (isHumanoid)
            {
                return mask.GetHumanoidBodyPartActive(AvatarMaskBodyPart.LeftLeg)
                    || mask.GetHumanoidBodyPartActive(AvatarMaskBodyPart.RightLeg);
            }
            foreach (LegGrounder.Leg leg in grounder.Legs)
            {
                string ankle = AnimationUtility.CalculateTransformPath(leg.LastJoint, animator.transform);
                for (int i = 0; i < mask.transformCount; i++)
                {
                    if (mask.GetTransformPath(i) == ankle && mask.GetTransformActive(i))
                    {
                        return true;
                    }
                }
            }
            return mask.transformCount == 0;
        }

        private static void AddStates(AnimatorStateMachine machine, AnimatorController controller, int layer, List<ContactClip> clips)
        {
            foreach (ChildAnimatorState child in machine.states)
            {
                AnimatorState state = child.state;
                bool isMirrored = state.mirror || state.mirrorParameterActive;
                AddMotion(controller.GetStateEffectiveMotion(state, layer), isMirrored, clips);
            }
            foreach (ChildAnimatorStateMachine child in machine.stateMachines)
            {
                AddStates(child.stateMachine, controller, layer, clips);
            }
        }

        private static void AddMotion(Motion motion, bool isMirrored, List<ContactClip> clips)
        {
            var tree = motion as BlendTree;
            if (tree != null)
            {
                foreach (ChildMotion child in tree.children)
                {
                    AddMotion(child.motion, isMirrored || child.mirror, clips);
                }
                return;
            }
            var clip = motion as AnimationClip;
            if (clip != null)
            {
                Add(clip, isMirrored, clips);
            }
        }

        private static void Add(AnimationClip clip, bool isMirrored, List<ContactClip> clips)
        {
            ContactClip entry = clips.Find(other => other.Clip == clip);
            if (entry == null)
            {
                entry = new ContactClip(clip);
                clips.Add(entry);
            }
            entry.IsMirrored = entry.IsMirrored || isMirrored;
        }

        // Replaces the clips that an override controller replaces.
        private static void ApplyOverrides(List<ContactClip> clips, AnimatorOverrideController overrides)
        {
            if (overrides == null)
            {
                return;
            }
            ApplyOverrides(clips, overrides.runtimeAnimatorController as AnimatorOverrideController);
            ContactClip[] originals = clips.ToArray();
            clips.Clear();
            foreach (ContactClip original in originals)
            {
                AnimationClip replacement = overrides[original.Clip];
                Add(replacement != null ? replacement : original.Clip, original.IsMirrored, clips);
            }
        }
    }
}
