using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>
    /// Shared Inspector for joint components: the joint's own settings, a Motion section showing
    /// only the speed limits its type supports, and the Gizmos section. Also used for custom
    /// ConstrainedJoint types.
    /// </summary>
    [CustomEditor(typeof(ConstrainedJoint), true)]
    public class ConstrainedJointEditor : UnityEditor.Editor
    {
        private const string MaxAngularSpeedLabel = "Max Angular Speed (°/s)";
        private const string MaxAngularSpeedTooltip = "Maximum rotation speed relative to the IK parent, in degrees per second. "
            + "Zero holds the joint still, but its parent can still carry it.";
        private const string MaxLinearSpeedLabel = "Max Linear Speed (m/s)";
        private const string MaxLinearSpeedTooltip = "Maximum travel speed along the slide axis, in meters per second. "
            + "Zero holds the slide still, but its parent can still carry it.";

        private PropertyField _limitSpeed;
        private HelpBox _ignoredLimit;
        private HelpBox _unsupported;
        private PropertyField _maxAngularSpeed;
        private PropertyField _maxLinearSpeed;
        private HelpBox _jointDisabled;

        public override VisualElement CreateInspectorGUI()
        {
            VisualElement root = OpenIKEditorUI.CreateRoot();

            SerializedProperty property = serializedObject.GetIterator();
            // The first visible property is the script reference.
            property.NextVisible(true);
            while (property.NextVisible(false))
            {
                if (!IsShownSeparately(property.name))
                {
                    root.Add(new PropertyField(property.Copy()));
                }
            }

            root.Add(OpenIKEditorUI.Header("Motion"));
            _limitSpeed = new PropertyField(serializedObject.FindProperty(nameof(ConstrainedJoint.limitSpeed)));
            root.Add(_limitSpeed);
            // Keeps the toggle reachable so an unsupported setting can be switched off.
            _ignoredLimit = new HelpBox("This joint type does not support speed limits, so Limit Speed has no effect. " +
                "Its runtime constraints must implement IAngularMotionProvider or ISegmentMotionProvider.", HelpBoxMessageType.Warning);
            root.Add(_ignoredLimit);
            _unsupported = new HelpBox("This joint type does not support speed limits.", HelpBoxMessageType.None);
            root.Add(_unsupported);
            _maxAngularSpeed = new PropertyField(serializedObject.FindProperty(nameof(ConstrainedJoint.maxAngularSpeed)), MaxAngularSpeedLabel);
            OpenIKEditorUI.SetTooltip(_maxAngularSpeed, MaxAngularSpeedTooltip);
            root.Add(_maxAngularSpeed);
            _maxLinearSpeed = new PropertyField(serializedObject.FindProperty(nameof(ConstrainedJoint.maxLinearSpeed)), MaxLinearSpeedLabel);
            OpenIKEditorUI.SetTooltip(_maxLinearSpeed, MaxLinearSpeedTooltip);
            root.Add(_maxLinearSpeed);
            _jointDisabled = new HelpBox("Joint Is Enabled is off, so this joint's constraints and speed limit are not used.",
                HelpBoxMessageType.Info);
            root.Add(_jointDisabled);

            var gizmos = new Foldout();
            gizmos.text = "Gizmos";
            gizmos.value = false;
            gizmos.AddToClassList(OpenIKEditorUI.BoldFoldoutClass);
            gizmos.AddToClassList(OpenIKEditorUI.SpaceClass);
            gizmos.Add(new PropertyField(serializedObject.FindProperty("gizmoMode")));
            bool hasRange = target as HingeIKJoint != null || target as BallSocketIKJoint != null;
            if (hasRange)
            {
                gizmos.Add(new PropertyField(serializedObject.FindProperty("rangeSize"), "Size"));
            }
            root.Add(gizmos);

            OpenIKEditorUI.Track(root, serializedObject, RefreshMotion);
            OpenIKEditorUI.RefreshEvery(root, RefreshMotion);
            RefreshMotion();
            return root;
        }

        private static bool IsShownSeparately(string propertyName)
        {
            return propertyName == "gizmoMode" ||
                   propertyName == "rangeSize" ||
                   propertyName == nameof(ConstrainedJoint.limitSpeed) ||
                   propertyName == nameof(ConstrainedJoint.maxAngularSpeed) ||
                   propertyName == nameof(ConstrainedJoint.maxLinearSpeed);
        }

        // Shows only the speed limits the joint type supports.
        private void RefreshMotion()
        {
            var joint = (ConstrainedJoint)target;
            JointMotionSupport support = joint.MotionSupport;
            SerializedProperty limitSpeed = serializedObject.FindProperty(nameof(ConstrainedJoint.limitSpeed));
            bool limitOn = limitSpeed.boolValue || limitSpeed.hasMultipleDifferentValues;
            bool supported = support != JointMotionSupport.None;
            bool angular = (support & JointMotionSupport.Angular) != 0;
            bool linear = (support & JointMotionSupport.Linear) != 0;
            bool jointEnabled = serializedObject.FindProperty(nameof(ConstrainedJoint.jointIsEnabled)).boolValue;

            OpenIKEditorUI.SetVisible(_limitSpeed, supported || limitOn);
            OpenIKEditorUI.SetVisible(_ignoredLimit, !supported && limitOn);
            OpenIKEditorUI.SetVisible(_unsupported, !supported && !limitOn);
            OpenIKEditorUI.SetVisible(_maxAngularSpeed, supported && angular);
            OpenIKEditorUI.SetVisible(_maxLinearSpeed, supported && linear);
            _maxAngularSpeed.SetEnabled(limitOn);
            _maxLinearSpeed.SetEnabled(limitOn);
            OpenIKEditorUI.SetVisible(_jointDisabled, supported && limitSpeed.boolValue && !jointEnabled);
        }
    }
}
