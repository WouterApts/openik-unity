using UnityEditor;
using UnityEngine.UIElements;

namespace OpenIK.Editor.Timeline
{
    // A personal setting, so it never changes a scene or a timeline. Shown in Preferences > OpenIK.
    internal static class TimelinePreviewSettings
    {
        private const string SolveIKLabel = "Solve IK in Timeline Preview";
        private const string SolveIKTooltip = "Shows the pose Play mode would show while you scrub a timeline.";
        // How often the toggle shows a change made in the Timeline Preview panel.
        private const long SyncMilliseconds = 250;

        private static readonly BoolPreference SolveIK = new("OpenIK.TimelinePreview.Enabled", true);

        internal static bool Enabled
        {
            get
            {
                return SolveIK.Value;
            }
            set
            {
                SolveIK.Value = value;
            }
        }

        [InitializeOnLoadMethod]
        private static void RegisterPreferences()
        {
            string[] keywords = { "Timeline", "Preview", SolveIKLabel };
            OpenIKPreferences.AddSection("Timeline Preview", CreatePreferences, SolveIK.ResetToDefault, keywords);
        }

        private static VisualElement CreatePreferences()
        {
            var toggle = new Toggle(SolveIKLabel);
            toggle.tooltip = SolveIKTooltip;
            toggle.value = Enabled;
            toggle.RegisterValueChangedCallback(change => Enabled = change.newValue);
            toggle.schedule.Execute(() => toggle.SetValueWithoutNotify(Enabled)).Every(SyncMilliseconds);
            return toggle;
        }
    }
}
