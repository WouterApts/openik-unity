using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // Lists the clips of a character's Animator Controller and creates contact curves in the chosen ones.
    internal sealed class ContactCurvesWindow : EditorWindow
    {
        [SerializeField] private LegGrounder grounder;

        private readonly List<Row> _rows = new();

        internal static void Open(LegGrounder grounder)
        {
            var window = GetWindow<ContactCurvesWindow>(true, "Create Contact Curves");
            window.minSize = new Vector2(420f, 320f);
            window.grounder = grounder;
            window.Rebuild();
            window.Show();
        }

        private void CreateGUI()
        {
            OpenIKEditorUI.AddStyleSheet(rootVisualElement);
            Rebuild();
        }

        private void Rebuild()
        {
            rootVisualElement.Clear();
            _rows.Clear();
            if (grounder == null)
            {
                return;
            }
            string problem = ContactCurveWriter.Problem(grounder);
            if (problem != null)
            {
                rootVisualElement.Add(new HelpBox(problem, HelpBoxMessageType.Warning));
                return;
            }

            rootVisualElement.Add(new HelpBox("Plays each clip on a hidden copy of the character and adds a curve for every foot: 1 while the foot is planted, 0 while it swings. " +
                "Choose all clips that move the legs. A clip without curves makes planted feet let go while it blends with the others.", HelpBoxMessageType.Info));
            var choose = new VisualElement();
            choose.AddToClassList(OpenIKEditorUI.RowClass);
            choose.Add(new Button(() => ChooseAll(true)) { text = "All" });
            choose.Add(new Button(() => ChooseAll(false)) { text = "None" });
            rootVisualElement.Add(choose);

            var list = new ScrollView();
            list.AddToClassList("openik-clip-list");
            rootVisualElement.Add(list);
            string[] parameters = ContactCurveWriter.ParameterNames(grounder);
            foreach (ContactClip clip in ContactClips.Find(grounder, grounder.FindContactAnimator()))
            {
                var row = new Row(clip, parameters);
                _rows.Add(row);
                list.Add(row);
            }

            rootVisualElement.Add(new HelpBox("Curves for a clip inside a model file, such as an FBX, go into its import settings. Undo does not remove them there.", HelpBoxMessageType.None));
            var create = new Button(CreateCurves);
            create.text = "Create Contact Curves";
            rootVisualElement.Add(create);
        }

        private void ChooseAll(bool chosen)
        {
            foreach (Row row in _rows)
            {
                row.Choose(chosen);
            }
        }

        private void CreateCurves()
        {
            if (grounder == null || Application.isPlaying)
            {
                return;
            }
            if (ContactCurveWriter.Problem(grounder) != null)
            {
                // The setup changed while the window was open. Show what is wrong with it.
                Rebuild();
                return;
            }
            var clips = new List<AnimationClip>();
            foreach (Row row in _rows)
            {
                if (row.IsChosen && row.Clip != null)
                {
                    clips.Add(row.Clip);
                }
            }
            if (clips.Count == 0)
            {
                return;
            }
            Dictionary<AnimationClip, AnimationCurve[]> created = ContactCurveWriter.Create(grounder, clips);
            foreach (Row row in _rows)
            {
                if (created.TryGetValue(row.Clip, out AnimationCurve[] curves))
                {
                    row.ShowResult(curves);
                }
            }
        }

        // One clip with its toggle, and a note about its curves.
        private sealed class Row : VisualElement
        {
            internal readonly AnimationClip Clip;
            private readonly Toggle _toggle;
            private readonly Label _note;

            internal bool IsChosen => _toggle.value;

            internal Row(ContactClip clip, string[] parameters)
            {
                Clip = clip.Clip;
                AddToClassList(OpenIKEditorUI.RowClass);
                _toggle = new Toggle { text = Clip.name };
                _toggle.AddToClassList(OpenIKEditorUI.RowFieldClass);
                Add(_toggle);
                _note = new Label();
                Add(_note);

                bool hasCurves = clip.HasCurves(parameters);
                bool isReadOnly = ContactClips.IsReadOnly(Clip);
                bool canWrite = !isReadOnly && !clip.IsMirrored;
                _toggle.value = canWrite && !hasCurves;
                _toggle.SetEnabled(canWrite);
                if (isReadOnly)
                {
                    _note.text = "Read-only";
                    _note.tooltip = "This clip cannot be changed. Use a copy of it in the Animator Controller to add curves.";
                }
                else if (clip.IsMirrored)
                {
                    _note.text = "Mirrored";
                    _note.tooltip = "A mirrored state plays this clip with left and right swapped, but Unity does not swap its curves. The legs use Sole Height for it.";
                }
                else if (hasCurves)
                {
                    _note.text = "Has curves";
                    _note.tooltip = "Choose this clip to replace its curves.";
                }
            }

            internal void Choose(bool chosen)
            {
                if (_toggle.enabledSelf)
                {
                    _toggle.value = chosen;
                }
            }

            // Shows how much of the clip each foot is planted, so a wrong result stands out.
            internal void ShowResult(AnimationCurve[] curves)
            {
                var shares = new List<string>();
                foreach (AnimationCurve curve in curves)
                {
                    shares.Add($"{ContactCurve.PlantedShare(curve) * 100f:0}%");
                }
                _note.text = "Planted " + string.Join(", ", shares);
                _note.tooltip = "The part of the clip in which each foot is planted, in the order of Legs.";
                _toggle.value = false;
            }
        }
    }
}
