using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.Animations;
using UnityEngine;

namespace OpenIK.Editor
{
    // Creates contact curves for the legs of a Leg Grounder and stores them in the clips.
    internal static class ContactCurveWriter
    {
        private const string UndoName = "Create contact curves";

        // A clip without a curve reads this value, which makes Leg Grounder use the sole height.
        private const float NoCurve = -1f;

        // Explains why contact curves cannot be created, or returns null when they can.
        internal static string Problem(LegGrounder grounder)
        {
            if (!grounder.ValidateSetup(out string problem))
            {
                return problem;
            }
            Animator animator = grounder.FindContactAnimator();
            if (animator == null)
            {
                return "Contact Curves needs an Animator. Assign one, or add it to Root.";
            }
            AnimatorController controller = ContactClips.FindController(animator);
            if (controller == null)
            {
                return "Contact Curves needs an Animator Controller on the Animator.";
            }
            if (ContactClips.IsReadOnly(controller))
            {
                return "The Animator Controller is read-only. Use a copy of it.";
            }
            for (int i = 0; i < grounder.Legs.Count; i++)
            {
                LegGrounder.Leg leg = grounder.Legs[i];
                if (!leg.LastJoint.IsChildOf(animator.transform))
                {
                    return $"Leg {i + 1} is not below the Animator, so its clips cannot move it.";
                }
                if (!leg.IsCalibrated)
                {
                    return "Calibrate the feet first.";
                }
            }
            return null;
        }

        // Names the first leg whose Contact Parameter the controller lacks, or returns null when there is none.
        internal static string MissingParameter(LegGrounder grounder)
        {
            AnimatorControllerParameter[] parameters = ContactClips.FindController(grounder.FindContactAnimator()).parameters;
            for (int i = 0; i < grounder.Legs.Count; i++)
            {
                string name = grounder.Legs[i].contactParameter;
                bool exists = Array.Exists(parameters, p => p.name == name && p.type == AnimatorControllerParameterType.Float);
                if (!exists)
                {
                    return $"Leg {i + 1} uses Sole Height, because the Animator Controller has no float parameter with the name in Contact Parameter.";
                }
            }
            return null;
        }

        // The Animator parameter of every leg. A leg without one of its own gets a name from its ankle bone.
        internal static string[] ParameterNames(LegGrounder grounder)
        {
            AnimatorControllerParameter[] parameters = ContactClips.FindController(grounder.FindContactAnimator()).parameters;
            var names = new string[grounder.Legs.Count];
            for (int i = 0; i < names.Length; i++)
            {
                LegGrounder.Leg leg = grounder.Legs[i];
                bool IsFree(string name)
                {
                    bool isOtherType = Array.Exists(parameters, p => p.name == name && p.type != AnimatorControllerParameterType.Float);
                    return !isOtherType && Array.IndexOf(names, name) < 0;
                }

                string chosen = leg.contactParameter;
                if (string.IsNullOrEmpty(chosen) || !IsFree(chosen))
                {
                    // Drop the rig namespace so "Rig:LeftFoot" becomes "LeftFootContact".
                    string bone = leg.LastJoint.name;
                    string baseName = bone.Substring(bone.LastIndexOf(':') + 1) + "Contact";
                    chosen = baseName;
                    for (int number = 2; !IsFree(chosen); number++)
                    {
                        chosen = baseName + number;
                    }
                }
                names[i] = chosen;
            }
            return names;
        }

        // Creates a curve for every leg in each clip, adds the Animator parameters, and assigns them to the
        // legs. Returns the curves by clip.
        internal static Dictionary<AnimationClip, AnimationCurve[]> Create(LegGrounder grounder, IReadOnlyList<AnimationClip> clips)
        {
            Animator animator = grounder.FindContactAnimator();
            string[] parameters = ParameterNames(grounder);
            var created = new Dictionary<AnimationClip, AnimationCurve[]>();
            try
            {
                for (int i = 0; i < clips.Count; i++)
                {
                    EditorUtility.DisplayProgressBar(UndoName, clips[i].name, (float)i / clips.Count);
                    created.Add(clips[i], CreateCurves(grounder, animator, clips[i]));
                }
            }
            finally
            {
                EditorUtility.ClearProgressBar();
            }

            Undo.IncrementCurrentGroup();
            Undo.SetCurrentGroupName(UndoName);
            AddParameters(ContactClips.FindController(animator), parameters);
            AssignParameters(grounder, parameters);
            // For each model file, the new curves of its clips by clip name.
            var models = new Dictionary<string, Dictionary<string, AnimationCurve[]>>();
            foreach (KeyValuePair<AnimationClip, AnimationCurve[]> entry in created)
            {
                AnimationClip clip = entry.Key;
                string path = AssetDatabase.GetAssetPath(clip);
                bool isInModel = AssetImporter.GetAtPath(path) as ModelImporter != null;
                if (!isInModel)
                {
                    WriteToClip(clip, parameters, entry.Value);
                    continue;
                }
                if (!models.ContainsKey(path))
                {
                    models.Add(path, new Dictionary<string, AnimationCurve[]>());
                }
                // Import settings store time as a fraction of the clip. A pose has no length.
                float scale = clip.length > 0f ? 1f / clip.length : 1f;
                models[path][clip.name] = Array.ConvertAll(entry.Value, curve => Transform(curve, scale, 0f));
            }
            // Importing a model again rebuilds every character in the scene that uses it, so do that last.
            foreach (KeyValuePair<string, Dictionary<string, AnimationCurve[]>> model in models)
            {
                WriteToModel(model.Key, parameters, model.Value);
            }
            return created;
        }

        private static AnimationCurve[] CreateCurves(LegGrounder grounder, Animator animator, AnimationClip clip)
        {
            SoleMotion motion = SoleMotion.Sample(grounder, animator, clip);
            var contacts = new FootContacts(motion);
            var curves = new AnimationCurve[grounder.Legs.Count];
            for (int leg = 0; leg < curves.Length; leg++)
            {
                curves[leg] = ContactCurve.Create(contacts.Find(leg), clip.length, motion.Loops);
            }
            return curves;
        }

        private static void WriteToClip(AnimationClip clip, string[] parameters, AnimationCurve[] curves)
        {
            Undo.RegisterCompleteObjectUndo(clip, UndoName);
            // A clip can start playing after its first key.
            float startTime = AnimationUtility.GetAnimationClipSettings(clip).startTime;
            for (int leg = 0; leg < curves.Length; leg++)
            {
                AnimationCurve curve = Transform(curves[leg], 1f, startTime);
                AnimationUtility.SetEditorCurve(clip, ContactClips.Binding(parameters[leg]), curve);
            }
            EditorUtility.SetDirty(clip);
        }

        // Clips inside a model file, such as an FBX, take extra curves from the file's import settings.
        private static void WriteToModel(string path, string[] parameters, Dictionary<string, AnimationCurve[]> curvesByClip)
        {
            // Change only the curves of these clips. In Unity 6000.6, ModelImporter.clipAnimations returns curves
            // without their keys, and assigning it again would empty the other curves in the file.
            var importer = (ModelImporter)AssetImporter.GetAtPath(path);
            using var serialized = new SerializedObject(importer);
            SerializedProperty animations = serialized.FindProperty("m_ClipAnimations");
            if (animations.arraySize == 0)
            {
                // The file still uses the default clip settings.
                importer.clipAnimations = importer.defaultClipAnimations;
                serialized.Update();
            }
            for (int i = 0; i < animations.arraySize; i++)
            {
                SerializedProperty animation = animations.GetArrayElementAtIndex(i);
                string clipName = animation.FindPropertyRelative("name").stringValue;
                if (!curvesByClip.TryGetValue(clipName, out AnimationCurve[] newCurves))
                {
                    continue;
                }
                SerializedProperty curves = animation.FindPropertyRelative("curves");
                for (int leg = 0; leg < parameters.Length; leg++)
                {
                    SetCurve(curves, parameters[leg], newCurves[leg]);
                }
            }
            serialized.ApplyModifiedPropertiesWithoutUndo();
            importer.SaveAndReimport();
        }

        // Adds a curve to the import settings of a clip. It replaces every curve with the same name.
        private static void SetCurve(SerializedProperty curves, string name, AnimationCurve curve)
        {
            for (int i = curves.arraySize - 1; i >= 0; i--)
            {
                if (curves.GetArrayElementAtIndex(i).FindPropertyRelative("name").stringValue == name)
                {
                    curves.DeleteArrayElementAtIndex(i);
                }
            }
            curves.arraySize++;
            SerializedProperty entry = curves.GetArrayElementAtIndex(curves.arraySize - 1);
            entry.FindPropertyRelative("name").stringValue = name;
            entry.FindPropertyRelative("curve").animationCurveValue = curve;
        }

        // Scales and moves a curve in time.
        private static AnimationCurve Transform(AnimationCurve curve, float scale, float offset)
        {
            Keyframe[] keys = curve.keys;
            for (int i = 0; i < keys.Length; i++)
            {
                Keyframe key = keys[i];
                keys[i] = new Keyframe(key.time * scale + offset, key.value, key.inTangent / scale, key.outTangent / scale);
            }
            return new AnimationCurve(keys);
        }

        // Adds the parameters that the controller lacks. The others also get the default value of a clip
        // without a curve, because Unity gives a new parameter 0.
        private static void AddParameters(AnimatorController controller, string[] names)
        {
            Undo.RegisterCompleteObjectUndo(controller, UndoName);
            AnimatorControllerParameter[] existing = controller.parameters;
            foreach (AnimatorControllerParameter parameter in existing)
            {
                if (Array.IndexOf(names, parameter.name) >= 0)
                {
                    parameter.defaultFloat = NoCurve;
                }
            }
            controller.parameters = existing;
            foreach (string name in names)
            {
                bool exists = Array.Exists(existing, p => p.name == name);
                if (!exists)
                {
                    controller.AddParameter(new AnimatorControllerParameter
                    {
                        name = name,
                        type = AnimatorControllerParameterType.Float,
                        defaultFloat = NoCurve
                    });
                }
            }
            EditorUtility.SetDirty(controller);
        }

        private static void AssignParameters(LegGrounder grounder, string[] parameters)
        {
            using var serialized = new SerializedObject(grounder);
            SerializedProperty legs = serialized.FindProperty("legs");
            for (int i = 0; i < parameters.Length; i++)
            {
                legs.GetArrayElementAtIndex(i).FindPropertyRelative("contactParameter").stringValue = parameters[i];
            }
            serialized.ApplyModifiedProperties();
        }
    }
}
