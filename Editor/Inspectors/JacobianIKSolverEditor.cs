using UnityEditor;

namespace OpenIK.Editor
{
    // Adds Jacobian-specific tooltips: Tolerance also covers orientation error, and the Orientation
    // Mode tooltip describes the selected mode.
    [CustomEditor(typeof(JacobianIKSolver))]
    public class JacobianIKSolverEditor : OpenIKSolverEditor
    {
        protected override string GetTooltip(SerializedProperty property)
        {
            switch (property.name)
            {
                case "tolerance":
                    return "Stop iterating when the combined position and weighted orientation error falls below this value.";
                case "orientationMode":
                    return GetOrientationModeInfo(property);
                default:
                    return base.GetTooltip(property);
            }
        }

        private static string GetOrientationModeInfo(SerializedProperty property)
        {
            if (property.enumValueIndex < 0 || property.enumValueIndex >= property.enumNames.Length)
            {
                return string.Empty;
            }

            switch (property.enumNames[property.enumValueIndex])
            {
                case "FullRotation":
                    return "Match the rotation of the second-to-last joint, which turns the last segment, to the target, including twist.";
                case "LastSegmentDirection":
                    return "Align the last segment, from the second-to-last joint to the end effector, with the target's forward axis (+Z), without matching twist.";
                case "None":
                    return "Solve for end-effector position only. Ignore target rotation.";
                default:
                    return string.Empty;
            }
        }
    }
}
