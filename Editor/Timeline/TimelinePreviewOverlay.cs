using UnityEditor;
using UnityEditor.Overlays;
using UnityEngine.UIElements;

namespace OpenIK.Editor.Timeline
{
    // The Timeline window and Game view do not host overlays, so the panel lives in the Scene view.
    [Overlay(typeof(SceneView), "OpenIK Timeline Preview", true)]
    internal sealed class TimelinePreviewOverlay : Overlay, ITransientOverlay
    {
        private const long RefreshMilliseconds = 100;

        private Toggle _solveToggle;
        private Label _statusLabel;
        private Label _skippedLabel;

        public bool visible => TimelinePreviewSession.IsPreviewing;

        public override VisualElement CreatePanelContent()
        {
            var root = new VisualElement();
            root.style.minWidth = 200;

            _solveToggle = new Toggle("Solve IK");
            _solveToggle.value = TimelinePreviewSettings.Enabled;
            _solveToggle.RegisterValueChangedCallback(OnSolveToggled);
            root.Add(_solveToggle);

            _statusLabel = new Label();
            root.Add(_statusLabel);

            _skippedLabel = new Label();
            root.Add(_skippedLabel);

            var rebuildButton = new Button(TimelinePreviewSession.Rebuild);
            rebuildButton.text = "Rebuild";
            rebuildButton.tooltip = "Simulates again from the start of the timeline.";
            root.Add(rebuildButton);

            root.schedule.Execute(Refresh).Every(RefreshMilliseconds);
            Refresh();
            return root;
        }

        private static void OnSolveToggled(ChangeEvent<bool> change)
        {
            TimelinePreviewSettings.Enabled = change.newValue;
        }

        private void Refresh()
        {
            _solveToggle.SetValueWithoutNotify(TimelinePreviewSettings.Enabled);
            _statusLabel.text = TimelinePreviewSession.Status;

            int skippedCount = TimelinePreviewSession.Skipped.Count;
            bool hasSkipped = skippedCount > 0;
            _skippedLabel.style.display = hasSkipped ? DisplayStyle.Flex : DisplayStyle.None;
            _skippedLabel.text = $"Skipped: {skippedCount}";
            _skippedLabel.tooltip = string.Join("\n", TimelinePreviewSession.Skipped);
        }
    }
}
