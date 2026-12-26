using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace OpenIK.Editor
{
    public static class SliderIKJointGizmos
    {
        [DrawGizmo(GizmoType.Active | GizmoType.NonSelected | GizmoType.Selected)]
        private static void DrawGizmo(SliderIKJoint joint, GizmoType gizmoType)
        {
            if (!ConstrainedJointGizmos.ShouldDraw(joint)) return;
            if (!joint.jointIsEnabled) return;

            Vector3 pos = joint.transform.position;
            Pose reference = ConstrainedJointGizmos.GetReferenceFrame(joint);
            Vector3 basePos = reference.position;
            Vector3 axisLocal = joint.slideAxis.sqrMagnitude > 1e-8f
                ? joint.slideAxis.normalized
                : Vector3.forward;
            Vector3 axisWorld = reference.rotation * axisLocal;
            Vector3 start = basePos + axisWorld * Mathf.Min(joint.minLength, joint.maxLength);
            Vector3 end = basePos + axisWorld * Mathf.Max(joint.minLength, joint.maxLength);

            var prevZTest = Handles.zTest;
            Handles.zTest = CompareFunction.Always;

            Color limitColor = OpenIKPreferences.JointLimitColor.Value;
            float jointSize = OpenIKPreferences.ScaledMarkerSize(0.08f);
            float endSize = OpenIKPreferences.ScaledMarkerSize(0.06f);
            Handles.color = limitColor;
            Handles.SphereHandleCap(0, pos, Quaternion.identity, jointSize, EventType.Repaint);
            Handles.DrawAAPolyLine(4f, start, end);
            Handles.SphereHandleCap(0, start, Quaternion.identity, endSize, EventType.Repaint);
            Handles.SphereHandleCap(0, end, Quaternion.identity, endSize, EventType.Repaint);

            Handles.color = OpenIKPreferences.Faded(limitColor, 0.3f);
            Handles.DrawDottedLine(pos, start, 4f);
            Handles.DrawDottedLine(pos, end, 4f);

            Handles.zTest = prevZTest;
        }
    }
}
