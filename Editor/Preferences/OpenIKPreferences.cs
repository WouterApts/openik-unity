using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // Personal editor settings shown in Preferences > OpenIK. They never change a scene or an asset.
    internal static class OpenIKPreferences
    {
        internal static readonly ColorPreference ChainColor = new("OpenIK.Gizmos.ChainColor", Color.red);
        internal static readonly ColorPreference JointLimitColor = new("OpenIK.Gizmos.JointLimitColor", Color.yellow);
        internal static readonly ColorPreference PoleColor = new("OpenIK.Gizmos.PoleColor", new Color(1f, 0.48f, 0.06f));
        internal static readonly ColorPreference TargetColor = new("OpenIK.Gizmos.TargetColor", new Color(0.3f, 0.85f, 0.35f));
        internal static readonly ColorPreference JunctionColor = new("OpenIK.Gizmos.JunctionColor", new Color(0.247f, 0.663f, 1f));
        internal static readonly ColorPreference AimColor = new("OpenIK.Gizmos.AimColor", Color.cyan);
        internal static readonly ColorPreference SoleColor = new("OpenIK.Gizmos.SoleColor", new Color(1f, 0.48f, 0.06f));
        internal static readonly FloatPreference MarkerSize = new("OpenIK.Gizmos.MarkerSize", 1f);
        internal static readonly FloatPreference LimitSize = new("OpenIK.Gizmos.LimitSize", 0.5f);

        internal static readonly BoolPreference PoseToolShowJoints = new("OpenIK.PoseTool.ShowJoints", false);

        internal const float MinGizmoSize = 0.1f;
        internal const float MaxGizmoSize = 4f;

        private static readonly List<PreferencesSection> Sections = new();

        // Highlighted chains use a lighter shade of the chain color.
        internal static Color ChainHighlightColor
        {
            get
            {
                Color chain = ChainColor.Value;
                Color lighter = Color.Lerp(chain, Color.white, 0.5f);
                lighter.a = chain.a;
                return lighter;
            }
        }

        internal static IReadOnlyList<PreferencesSection> AdditionalSections => Sections;

        // Scales the world size of a joint, pole, target, or junction marker by the Marker Size preference.
        internal static float ScaledMarkerSize(float size)
        {
            return size * MarkerSize.Value;
        }

        // Scales a joint's own limit gizmo Size by the Limit Size preference.
        internal static float ScaledLimitSize(float size)
        {
            return size * LimitSize.Value;
        }

        // Keeps the color and multiplies its alpha, so a fade still respects a translucent user color.
        internal static Color Faded(Color color, float alpha)
        {
            return new Color(color.r, color.g, color.b, color.a * alpha);
        }

        // Lets an optional editor assembly, such as Timeline Preview, add its own section to the page.
        internal static void AddSection(string header, Func<VisualElement> createGUI, Action resetToDefaults, IEnumerable<string> keywords)
        {
            Sections.RemoveAll(section => section.Header == header);
            Sections.Add(new PreferencesSection(header, createGUI, resetToDefaults, keywords));
        }

        internal static void ResetAllToDefault()
        {
            ChainColor.ResetToDefault();
            JointLimitColor.ResetToDefault();
            PoleColor.ResetToDefault();
            TargetColor.ResetToDefault();
            JunctionColor.ResetToDefault();
            AimColor.ResetToDefault();
            SoleColor.ResetToDefault();
            MarkerSize.ResetToDefault();
            LimitSize.ResetToDefault();
            PoseToolShowJoints.ResetToDefault();

            foreach (PreferencesSection section in Sections)
            {
                section.ResetToDefaults();
            }
        }
    }

    internal sealed class PreferencesSection
    {
        internal PreferencesSection(string header, Func<VisualElement> createGUI, Action resetToDefaults, IEnumerable<string> keywords)
        {
            Header = header;
            CreateGUI = createGUI;
            ResetToDefaults = resetToDefaults;
            Keywords = keywords;
        }

        internal string Header { get; }
        internal Func<VisualElement> CreateGUI { get; }
        internal Action ResetToDefaults { get; }
        internal IEnumerable<string> Keywords { get; }
    }
}
