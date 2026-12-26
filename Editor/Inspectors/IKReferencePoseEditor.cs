using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    [CustomEditor(typeof(IKReferencePose))]
    public sealed class IKReferencePoseEditor : UnityEditor.Editor
    {
        private const string PreviewStateKey = "OpenIK.ReferencePose.Preview";

        private ReferencePosePreview _preview;
        private readonly List<OpenIKSolverBase> _solvers = new();
        private HelpBox _noCapture;
        private Button _capture;
        private Button _apply;
        private Label _summary;
        private Foldout _solversFoldout;
        private VisualElement _solverList;
        private HelpBox _noSolvers;
        private Foldout _previewFoldout;
        private HelpBox _hierarchyChanged;
        private HelpBox _noMesh;
        private IMGUIContainer _previewView;
        private Label _previewHint;

        private IKReferencePose Pose => (IKReferencePose)target;

        private void OnEnable()
        {
            Undo.undoRedoPerformed += ResetPreview;
            // Preview scenes can raise hierarchy notifications too. Keep their camera state when repainting.
            EditorApplication.hierarchyChanged += RepaintPreview;
        }

        private void OnDisable()
        {
            Undo.undoRedoPerformed -= ResetPreview;
            EditorApplication.hierarchyChanged -= RepaintPreview;
            ResetPreview();
        }

        private void ResetPreview()
        {
            _preview?.Dispose();
            _preview = null;
            RepaintPreview();
        }

        private void RepaintPreview()
        {
            _previewView?.MarkDirtyRepaint();
        }

        public override VisualElement CreateInspectorGUI()
        {
            VisualElement root = OpenIKEditorUI.CreateRoot();

            _noCapture = new HelpBox("Put the rig in its reference pose, for example a T-pose, then click Capture Reference Pose. Solvers measure joint limits and segment lengths from this pose.",
                HelpBoxMessageType.Info);
            root.Add(_noCapture);
            _capture = new Button(Capture);
            _capture.tooltip = "Saves the rig's current pose as the reference pose. You can undo this.";
            root.Add(_capture);
            _apply = new Button(Apply);
            _apply.text = "Apply Reference Pose";
            _apply.tooltip = "Puts the rig back in the saved reference pose. You can undo this.";
            root.Add(_apply);
            _summary = new Label();
            _summary.AddToClassList(OpenIKEditorUI.NoteClass);
            root.Add(_summary);

            _solversFoldout = new Foldout();
            _solversFoldout.value = false;
            _solversFoldout.RegisterValueChangedCallback(_ => Refresh());
            root.Add(_solversFoldout);
            _solverList = new VisualElement();
            _solverList.SetEnabled(false);
            root.Add(_solverList);
            _noSolvers = new HelpBox("Assign this component to the Reference Pose field of the rig's solvers.", HelpBoxMessageType.Info);
            root.Add(_noSolvers);

            _previewFoldout = new Foldout();
            _previewFoldout.text = "Preview";
            _previewFoldout.value = SessionState.GetBool(PreviewStateKey, true);
            _previewFoldout.RegisterValueChangedCallback(OnPreviewExpanded);
            root.Add(_previewFoldout);
            _hierarchyChanged = new HelpBox("The rig hierarchy has changed. To preview the reference pose, update it first.",
                HelpBoxMessageType.Warning);
            root.Add(_hierarchyChanged);
            _noMesh = new HelpBox("This rig has no visible mesh to preview.", HelpBoxMessageType.Info);
            root.Add(_noMesh);
            // The 3D preview draws through PreviewRenderUtility, which renders inside an IMGUI container.
            _previewView = new IMGUIContainer(DrawPreview);
            _previewView.AddToClassList("openik-preview");
            root.Add(_previewView);
            _previewHint = new Label("Left-drag to orbit · Right-drag to pan · Scroll to zoom");
            _previewHint.AddToClassList(OpenIKEditorUI.NoteClass);
            _previewHint.AddToClassList(OpenIKEditorUI.MiniLabelClass);
            root.Add(_previewHint);

            OpenIKEditorUI.Track(root, serializedObject, Refresh);
            OpenIKEditorUI.RefreshEvery(root, Refresh);
            Refresh();
            return root;
        }

        private void Capture()
        {
            IKReferencePose pose = Pose;
            Undo.RecordObject(pose, "Capture reference pose");
            pose.Capture();
            PrefabUtility.RecordPrefabInstancePropertyModifications(pose);
            ResetPreview();
            Refresh();
        }

        private void Apply()
        {
            IKReferencePose pose = Pose;
            Undo.RecordObjects(pose.Transforms.Where(captured => captured != null).ToArray<Object>(), "Apply reference pose");
            pose.Apply();
            foreach (Transform captured in pose.Transforms)
            {
                if (captured != null)
                {
                    PrefabUtility.RecordPrefabInstancePropertyModifications(captured);
                }
            }
        }

        private void OnPreviewExpanded(ChangeEvent<bool> change)
        {
            if (change.target != _previewFoldout)
            {
                return;
            }
            SessionState.SetBool(PreviewStateKey, change.newValue);
            if (!change.newValue)
            {
                ResetPreview();
            }
            Refresh();
        }

        private void Refresh()
        {
            IKReferencePose pose = Pose;
            if (pose == null)
            {
                return;
            }
            int count = pose.TransformCount;
            bool captured = count > 0;
            bool playing = Application.isPlaying;

            OpenIKEditorUI.SetVisible(_noCapture, !captured);
            if (captured)
            {
                _capture.text = "Update Reference Pose";
            }
            else
            {
                _capture.text = "Capture Reference Pose";
            }
            _capture.SetEnabled(!playing);
            _apply.SetEnabled(!playing && captured);
            OpenIKEditorUI.SetVisible(_summary, captured);
            _summary.text = $"{count} transform{Plural(count)} captured";

            RefreshSolvers(pose);
            RefreshPreviewArea(pose, captured);
        }

        private void RefreshSolvers(IKReferencePose pose)
        {
            OpenIKSolverBase[] solvers = Resources.FindObjectsOfTypeAll<OpenIKSolverBase>()
                .Where(solver => !EditorUtility.IsPersistent(solver) && solver.ReferencePose == pose).ToArray();
            _solversFoldout.text = $"Used by {solvers.Length} solver{Plural(solvers.Length)}";
            OpenIKEditorUI.SetVisible(_solverList, _solversFoldout.value);
            OpenIKEditorUI.SetVisible(_noSolvers, solvers.Length == 0);

            if (_solvers.SequenceEqual(solvers))
            {
                return;
            }
            _solvers.Clear();
            _solvers.AddRange(solvers);
            _solverList.Clear();
            foreach (OpenIKSolverBase solver in solvers)
            {
                var field = new ObjectField();
                field.objectType = typeof(OpenIKSolverBase);
                field.allowSceneObjects = true;
                field.value = solver;
                _solverList.Add(field);
            }
        }

        private void RefreshPreviewArea(IKReferencePose pose, bool captured)
        {
            bool showArea = _previewFoldout.value && captured;
            bool hierarchyChanged = false;
            if (showArea)
            {
                hierarchyChanged = pose.Transforms.Any(t => t == null || !t.IsChildOf(pose.transform)) ||
                    pose.GetComponentsInChildren<Transform>(true).Length != pose.TransformCount;
            }
            OpenIKEditorUI.SetVisible(_hierarchyChanged, hierarchyChanged);

            bool canPreview = showArea && !hierarchyChanged;
            if (canPreview && _preview == null)
            {
                _preview = new ReferencePosePreview(pose);
            }
            bool hasModel = canPreview && _preview.HasModel;
            OpenIKEditorUI.SetVisible(_noMesh, canPreview && !hasModel);
            OpenIKEditorUI.SetVisible(_previewView, hasModel);
            OpenIKEditorUI.SetVisible(_previewHint, hasModel);
        }

        private void DrawPreview()
        {
            if (_preview == null || !_preview.HasModel)
            {
                return;
            }
            Rect area = _previewView.contentRect;
            _preview.Draw(new Rect(0f, 0f, area.width, area.height));
        }

        private static string Plural(int count)
        {
            if (count == 1)
            {
                return string.Empty;
            }
            return "s";
        }
    }
}
