using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace OpenIK.Editor
{
    public static class ConstrainedJointGizmos
    {
        /// <summary>
        /// Draws the swing-cone center axis line and joint dot for a ball-socket joint.
        /// </summary>
        public static void DrawConstraintAxis(BallSocketIKJoint joint)
        {
            if (!joint.jointIsEnabled) return;

            Vector3 pos = joint.transform.position;
            Quaternion rot = GetReferenceFrame(joint).rotation;
            Vector3 constraintAxisWorld = rot * joint.constraintAxis.normalized;
            float axisLength = OpenIKPreferences.ScaledLimitSize(joint.RangeSize);
            Vector3 tip = pos + constraintAxisWorld * axisLength;

            var prevZTest = Handles.zTest;
            Handles.zTest = CompareFunction.Always;
            Handles.color = OpenIKPreferences.JointLimitColor.Value;
            Handles.DrawAAPolyLine(4f, pos, tip);
            Handles.SphereHandleCap(0, pos, Quaternion.identity, OpenIKPreferences.ScaledMarkerSize(0.08f), EventType.Repaint);
            Handles.zTest = prevZTest;
        }

        /// <summary>
        /// Returns true if this joint's gizmos should draw right now.
        /// </summary>
        public static bool ShouldDraw(ConstrainedJoint joint)
        {
            if (joint.GizmoMode == GizmoDrawMode.Always)
                return true;

            // SelectedOnly: only when this exact transform is selected
            return Selection.activeTransform == joint.transform;
        }

        /// <summary>Returns the joint's constraint frame for drawing gizmos.</summary>
        /// <param name="joint">The constrained joint to draw.</param>
        /// <returns>
        /// In Edit mode, the joint's pose in the IKReferencePose on it or an ancestor, following its current
        /// Transform parent. Otherwise, the joint component's constraint frame. The result uses world space.
        /// </returns>
        public static Pose GetReferenceFrame(ConstrainedJoint joint)
        {
            Transform t = joint.transform;
            IKReferencePose reference = Application.isPlaying ? null : t.GetComponentInParent<IKReferencePose>(true);
            // This places the gizmo relative to the Transform parent, not the IK parent. If the chain skips a
            // transform and that transform is posed, the gizmo moves with it.
            if (reference != null && t.parent != null && reference.TryGetRelativePose(t, t.parent, out Vector3 position, out Quaternion rotation))
                return new Pose(t.parent.position + t.parent.rotation * position, t.parent.rotation * rotation);
            return new Pose(joint.GetConstraintBasePosition(), joint.GetConstraintBaseRotation());
        }
    }
}
