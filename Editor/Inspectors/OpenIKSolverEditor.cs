using System.Collections.Generic;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>
    /// Shared Inspector for solver components: Execution, the chain, Solving, the solver's own
    /// settings in declaration order, and then the Motion, Animation, Performance, and Gizmos sections.
    /// Also used for custom OpenIKSolverBase types.
    /// </summary>
    [CustomEditor(typeof(OpenIKSolverBase), true)]
    public class OpenIKSolverEditor : UnityEditor.Editor
    {
        private const string UpdateModeProperty = "updateMode";
        private const string InterpolateProperty = "interpolate";
        private const string ApplyModeProperty = "applyMode";
        private const string TargetProperty = "target";
        private const string JointsProperty = "chainJoints";
        private const string PolesProperty = "poles";
        private const string ToleranceProperty = "tolerance";
        private const string MaxIterationsProperty = "maxIterations";
        private const string ReferencePoseProperty = "referencePose";
        private const string SolveFromReferencePoseProperty = "solveFromReferencePose";
        private const string SynchronizeProperty = "synchronizeLimitedJoints";
        private const string WeightProperty = "weight";
        private const string ResetBeforeAnimationProperty = "resetBeforeAnimation";
        private const string StaticConfigurationProperty = "staticSolverConfiguration";
        private const string GizmoModeProperty = "gizmoMode";

        // These are placed by hand, because Unity lists the fields of OpenIKSolverBase before those of
        // SingleChainSolverBase, which would put Max Iterations above the chain.
        private static readonly HashSet<string> PlacedProperties = new()
        {
            UpdateModeProperty, InterpolateProperty, ApplyModeProperty,
            TargetProperty, JointsProperty, PolesProperty,
            ToleranceProperty, MaxIterationsProperty, SolveFromReferencePoseProperty,
            SynchronizeProperty, WeightProperty, ResetBeforeAnimationProperty, StaticConfigurationProperty, GizmoModeProperty,
            ReferencePoseProperty
        };

        public override VisualElement CreateInspectorGUI()
        {
            VisualElement root = OpenIKEditorUI.CreateRoot();

            AddField(root, UpdateModeProperty);
            AddInterpolateField(root);
            AddField(root, ApplyModeProperty);

            root.Add(CreateChainSection());
            AddSolvingSection(root);
            root.Add(CreateSolverSettings());

            AddSection(root, "Motion", SynchronizeProperty);
            AddSection(root, "Animation", WeightProperty);
            AddField(root, ResetBeforeAnimationProperty);

            SerializedProperty staticConfiguration = AddSection(root, "Performance", StaticConfigurationProperty);
            if (staticConfiguration != null)
            {
                root.Add(CreateStaticConfigurationNotice(staticConfiguration));
            }

            AddSection(root, "Gizmos", GizmoModeProperty);
            return root;
        }

        /// <summary>
        /// Creates the chain setup shown below the Execution settings. The default shows Target, Joints, and
        /// the Poles foldout of a SingleChainSolverBase.
        /// </summary>
        /// <returns>The element that holds the chain fields.</returns>
        protected virtual VisualElement CreateChainSection()
        {
            var section = new VisualElement();
            AddField(section, TargetProperty);

            SerializedProperty joints = serializedObject.FindProperty(JointsProperty);
            if (joints != null)
            {
                section.Add(CreateJointList(CreateField(joints)));
            }

            SerializedProperty poles = serializedObject.FindProperty(PolesProperty);
            if (poles != null)
            {
                section.Add(new PoleListElement(serializedObject, poles));
            }
            return section;
        }

        /// <summary>
        /// Creates the solver type's own settings. The default shows every field that the other sections do
        /// not, in declaration order.
        /// </summary>
        /// <returns>The element that holds the settings.</returns>
        protected virtual VisualElement CreateSolverSettings()
        {
            var section = new VisualElement();
            SerializedProperty property = serializedObject.GetIterator();
            // The first visible property is the script reference.
            property.NextVisible(true);
            while (property.NextVisible(false))
            {
                if (!PlacedProperties.Contains(property.name))
                {
                    section.Add(CreateField(property.Copy()));
                }
            }
            return section;
        }

        /// <summary>The label of a solver field. Override to rename a field for one solver type.</summary>
        /// <param name="property">The serialized field.</param>
        /// <returns>The label to show.</returns>
        protected virtual string GetLabel(SerializedProperty property)
        {
            if (property.name == JointsProperty)
            {
                return "Joints";
            }
            bool fabrik = target as FABRIKSolver != null;
            if (fabrik && property.name == "useSingularityHandling")
            {
                return "Singularity Handling";
            }
            return property.displayName;
        }

        /// <summary>
        /// The tooltip of a solver field. Override to replace the field's [Tooltip] text for one solver type.
        /// The Inspector asks again when the field's value changes.
        /// </summary>
        /// <param name="property">The serialized field.</param>
        /// <returns>The tooltip to show.</returns>
        protected virtual string GetTooltip(SerializedProperty property)
        {
            return property.tooltip;
        }

        /// <summary>Creates a field for a solver property, with the label and tooltip of GetLabel and GetTooltip.</summary>
        /// <param name="property">The serialized field.</param>
        /// <returns>A PropertyField that the Inspector binds to the property.</returns>
        protected PropertyField CreateField(SerializedProperty property)
        {
            var field = new PropertyField(property, GetLabel(property));
            string tooltip = GetTooltip(property);
            bool customTooltip = tooltip != property.tooltip;
            if (customTooltip)
            {
                string path = property.propertyPath;
                OpenIKEditorUI.SetTooltip(field, tooltip);
                field.RegisterValueChangeCallback(_ => OpenIKEditorUI.SetTooltip(field, GetTooltip(serializedObject.FindProperty(path))));
            }
            return field;
        }

        // Shows a joint list with a regular-weight header, like the fields around it.
        internal static PropertyField CreateJointList(PropertyField list)
        {
            list.AddToClassList("openik-joint-list");
            return list;
        }

        private void AddField(VisualElement parent, string propertyName)
        {
            SerializedProperty property = serializedObject.FindProperty(propertyName);
            if (property != null)
            {
                parent.Add(CreateField(property));
            }
        }

        // Tolerance carries the Solving header. Solvers without one get the header on its own.
        private void AddSolvingSection(VisualElement root)
        {
            bool hasTolerance = serializedObject.FindProperty(ToleranceProperty) != null;
            if (hasTolerance)
            {
                AddField(root, ToleranceProperty);
            }
            else
            {
                root.Add(OpenIKEditorUI.Header("Solving"));
            }

            // The two-bone solver places the limb in one step and never iterates.
            bool twoBone = target as TwoBoneIKSolver != null;
            if (!twoBone)
            {
                AddField(root, MaxIterationsProperty);
            }

            AddField(root, ReferencePoseProperty);
            AddField(root, SolveFromReferencePoseProperty);
        }

        // Interpolate only matters in FixedUpdate mode, so it is shown indented below Update Mode.
        private void AddInterpolateField(VisualElement root)
        {
            SerializedProperty interpolate = serializedObject.FindProperty(InterpolateProperty);
            SerializedProperty updateMode = serializedObject.FindProperty(UpdateModeProperty);
            if (interpolate == null || updateMode == null)
            {
                return;
            }

            PropertyField field = CreateField(interpolate);
            field.AddToClassList(OpenIKEditorUI.IndentClass);
            root.Add(field);
            ShowInterpolate(field, updateMode);
            OpenIKEditorUI.Track(root, updateMode, () => ShowInterpolate(field, updateMode));
        }

        private static void ShowInterpolate(VisualElement field, SerializedProperty updateMode)
        {
            bool fixedUpdate = updateMode.hasMultipleDifferentValues || updateMode.intValue == (int)UpdateMode.FixedUpdate;
            OpenIKEditorUI.SetVisible(field, fixedUpdate);
        }

        private SerializedProperty AddSection(VisualElement root, string header, string propertyName)
        {
            SerializedProperty property = serializedObject.FindProperty(propertyName);
            if (property == null)
            {
                return null;
            }
            root.Add(OpenIKEditorUI.Header(header));
            root.Add(CreateField(property));
            return property;
        }

        // In Play mode, explains that a static solver configuration ignores later setting changes.
        private static HelpBox CreateStaticConfigurationNotice(SerializedProperty staticSolverConfiguration)
        {
            var notice = new HelpBox("Static Solver Configuration is on. Joint constraints, speed limits, and pole sections " +
                "were read when the solver started. Turn this off to apply changes to them.", HelpBoxMessageType.Info);
            ShowStaticConfigurationNotice(notice, staticSolverConfiguration);
            OpenIKEditorUI.RefreshEvery(notice, () => ShowStaticConfigurationNotice(notice, staticSolverConfiguration));
            return notice;
        }

        private static void ShowStaticConfigurationNotice(VisualElement notice, SerializedProperty staticSolverConfiguration)
        {
            bool on = staticSolverConfiguration.boolValue || staticSolverConfiguration.hasMultipleDifferentValues;
            OpenIKEditorUI.SetVisible(notice, Application.isPlaying && on);
        }
    }
}
