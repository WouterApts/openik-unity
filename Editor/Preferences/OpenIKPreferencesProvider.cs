using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // Builds Preferences > OpenIK with the layout of Unity's own pages, such as Colors and Scene View.
    internal static class OpenIKPreferencesProvider
    {
        private const string PreferencesPath = "Preferences/OpenIK";
        // How often the page shows values that changed elsewhere, such as Show Joints in the Pose Tool.
        private const long SyncMilliseconds = 250;

        private static readonly string[] Keywords =
        {
            "OpenIK", "IK", "Gizmos", "Chains", "Joint Limits", "Poles", "Pose Tool Targets", "Multi FABRIK Junctions",
            "Aim IK Direction", "Leg Grounder Soles", "Marker Size", "Limit Size", "Pose Tool", "Show Joints"
        };

        [SettingsProvider]
        private static SettingsProvider CreateProvider()
        {
            var keywords = new List<string>(Keywords);
            foreach (PreferencesSection section in OpenIKPreferences.AdditionalSections)
            {
                keywords.Add(section.Header);
                keywords.AddRange(section.Keywords);
            }

            var provider = new SettingsProvider(PreferencesPath, SettingsScope.User, keywords);
            provider.label = "OpenIK";
            provider.activateHandler = (searchContext, root) => BuildPage(root);
            return provider;
        }

        private static void BuildPage(VisualElement root)
        {
            root.Clear();
            OpenIKEditorUI.AddStyleSheet(root);
            var page = new VisualElement();
            page.AddToClassList("openik-preferences");
            var syncs = new List<Action>();

            var gizmos = new Label("Gizmos");
            gizmos.AddToClassList(OpenIKEditorUI.BoldClass);
            page.Add(gizmos);
            page.Add(ColorRow("Chains", "Joints and segments of a solver chain. Chains of the selected Multi FABRIK joint use a lighter shade.",
                OpenIKPreferences.ChainColor, syncs));
            page.Add(ColorRow("Joint Limits", "Hinge arcs, ball socket swing limits, and slider travel.",
                OpenIKPreferences.JointLimitColor, syncs));
            page.Add(ColorRow("Poles", "Pole targets, their lines to the bend joint, and the section each pole turns. Also the pole buttons of the Pose Tool.",
                OpenIKPreferences.PoleColor, syncs));
            page.Add(ColorRow("Pose Tool Targets", "The target buttons that the Pose Tool draws in the Scene view.",
                OpenIKPreferences.TargetColor, syncs));
            page.Add(ColorRow("Multi FABRIK Junctions", "Junction markers and the lines from each Multi FABRIK chain tip to its target.",
                OpenIKPreferences.JunctionColor, syncs));
            page.Add(ColorRow("Aim IK Direction", "The aim axis of an Aim IK solver and its line to the target.",
                OpenIKPreferences.AimColor, syncs));
            page.Add(ColorRow("Leg Grounder Soles", "The sole guides that a selected Leg Grounder draws for each foot.",
                OpenIKPreferences.SoleColor, syncs));
            page.Add(SizeSlider("Marker Size", "Scales the spheres and cubes that mark joints, poles, targets, and Multi FABRIK junctions.",
                OpenIKPreferences.MarkerSize, syncs));
            page.Add(SizeSlider("Limit Size", "Scales the hinge arcs, ball socket swing limits, and constraint axes, on top of the Size set on each joint. " +
                "Slider travel always shows its real length.", OpenIKPreferences.LimitSize, syncs));

            page.Add(OpenIKEditorUI.Header("Pose Tool"));
            page.Add(PreferenceToggle("Show Joints", "Show the joints of every enabled solver in the Scene view while posing.",
                OpenIKPreferences.PoseToolShowJoints, syncs));

            foreach (PreferencesSection section in OpenIKPreferences.AdditionalSections)
            {
                page.Add(OpenIKEditorUI.Header(section.Header));
                page.Add(section.CreateGUI());
            }

            var resetAll = new Button(() => ResetAll(root));
            resetAll.text = "Reset All to Default";
            resetAll.AddToClassList("openik-preferences-button");
            resetAll.AddToClassList(OpenIKEditorUI.SpaceClass);
            page.Add(resetAll);

            root.Add(page);
            page.schedule.Execute(() => Sync(syncs)).Every(SyncMilliseconds);
        }

        private static void ResetAll(VisualElement root)
        {
            OpenIKPreferences.ResetAllToDefault();
            SceneView.RepaintAll();
            BuildPage(root);
        }

        private static void Sync(List<Action> syncs)
        {
            foreach (Action sync in syncs)
            {
                sync();
            }
        }

        // Matches a row on Unity's Colors page: the color field, then its own reset button.
        private static VisualElement ColorRow(string label, string tooltip, ColorPreference preference, List<Action> syncs)
        {
            var row = new VisualElement();
            row.AddToClassList(OpenIKEditorUI.RowClass);

            var field = new ColorField(label);
            field.tooltip = tooltip;
            field.value = preference.Value;
            field.AddToClassList(OpenIKEditorUI.RowFieldClass);
            field.RegisterValueChangedCallback(change =>
            {
                preference.Value = change.newValue;
                SceneView.RepaintAll();
            });
            row.Add(field);

            var reset = new Button(() =>
            {
                preference.ResetToDefault();
                field.SetValueWithoutNotify(preference.Value);
                SceneView.RepaintAll();
            });
            reset.text = "Reset to Default";
            reset.AddToClassList("openik-preferences-button");
            row.Add(reset);

            syncs.Add(() => field.SetValueWithoutNotify(preference.Value));
            return row;
        }

        private static Slider SizeSlider(string label, string tooltip, FloatPreference preference, List<Action> syncs)
        {
            var slider = new Slider(label, OpenIKPreferences.MinGizmoSize, OpenIKPreferences.MaxGizmoSize);
            slider.showInputField = true;
            slider.tooltip = tooltip;
            slider.value = preference.Value;
            slider.RegisterValueChangedCallback(change =>
            {
                preference.Value = change.newValue;
                SceneView.RepaintAll();
            });
            syncs.Add(() => slider.SetValueWithoutNotify(preference.Value));
            return slider;
        }

        private static Toggle PreferenceToggle(string label, string tooltip, BoolPreference preference, List<Action> syncs)
        {
            var toggle = new Toggle(label);
            toggle.tooltip = tooltip;
            toggle.value = preference.Value;
            toggle.RegisterValueChangedCallback(change =>
            {
                preference.Value = change.newValue;
                SceneView.RepaintAll();
            });
            syncs.Add(() => toggle.SetValueWithoutNotify(preference.Value));
            return toggle;
        }
    }
}
