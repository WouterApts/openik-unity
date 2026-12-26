using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>Inspector for an aim solver, with Scene view lines for its joints, aim direction, and pole.</summary>
    [CustomEditor(typeof(AimIKSolver))]
    [CanEditMultipleObjects]
    public class AimIKSolverEditor : OpenIKSolverEditor
    {
        private static readonly string[] ChainFields = { "target", "aimTransform" };
        private static readonly string[] SettingsFields = { "aimAxis", "maxAimAngle", "poleTarget", "poleAxis", "poleWeight" };

        protected override VisualElement CreateChainSection()
        {
            VisualElement section = CreateFields(ChainFields);
            SerializedProperty joints = serializedObject.FindProperty("joints");
            var list = new PropertyField(joints);
            OpenIKEditorUI.SetUpNewItems(list, joints, (joint, _) => joint.boxedValue = new AimIKSolver.AimJoint(null));
            section.Add(list);
            AddSetupNote(section);
            return section;
        }

        protected override VisualElement CreateSolverSettings()
        {
            return CreateFields(SettingsFields);
        }

        protected override string GetLabel(SerializedProperty property)
        {
            if (property.name == "tolerance")
            {
                return "Tolerance (degrees)";
            }
            return base.GetLabel(property);
        }

        private VisualElement CreateFields(string[] fields)
        {
            var section = new VisualElement();
            foreach (string field in fields)
            {
                section.Add(new PropertyField(serializedObject.FindProperty(field)));
            }
            return section;
        }

        // Names the first setup problem before Play mode logs it, and a missing Target, which is not an error.
        private void AddSetupNote(VisualElement section)
        {
            if (serializedObject.isEditingMultipleObjects)
            {
                return;
            }
            var solver = (AimIKSolver)target;
            var note = new HelpBox();
            section.Add(note);
            void Refresh()
            {
                if (solver == null)
                {
                    return;
                }
                bool isValid = solver.ValidateSetup(out string problem);
                note.messageType = HelpBoxMessageType.Warning;
                if (isValid && solver.Target == null)
                {
                    note.messageType = HelpBoxMessageType.Info;
                    problem = "Without a Target, this solver does nothing.";
                }
                note.text = problem;
                OpenIKEditorUI.SetVisible(note, !string.IsNullOrEmpty(problem));
            }
            OpenIKEditorUI.RefreshEvery(section, Refresh);
            Refresh();
        }

        [DrawGizmo(GizmoType.Active | GizmoType.Selected | GizmoType.NonSelected)]
        private static void DrawAim(AimIKSolver solver, GizmoType type)
        {
            if (solver.GizmoMode != GizmoDrawMode.Always && (type & GizmoType.Selected) == 0) return;
            Color previous = Handles.color;
            Handles.color = OpenIKPreferences.ChainColor.Value;
            float jointSize = OpenIKPreferences.ScaledMarkerSize(0.06f);
            Transform last = null;
            foreach (AimIKSolver.AimJoint joint in solver.Joints)
            {
                if (joint?.transform == null) continue;
                if (last) Handles.DrawLine(last.position, joint.transform.position);
                Handles.SphereHandleCap(0, joint.transform.position, Quaternion.identity, jointSize, EventType.Repaint);
                last = joint.transform;
            }
            if (solver.AimTransform)
            {
                Vector3 origin = solver.AimTransform.position;
                float length = solver.Target ? Vector3.Distance(origin, solver.Target.position) : 1f;
                Handles.color = OpenIKPreferences.AimColor.Value;
                Handles.DrawLine(origin, origin + solver.AimTransform.TransformDirection(solver.AimAxis.normalized) * length);
                if (solver.Target)
                {
                    float targetSize = OpenIKPreferences.ScaledMarkerSize(0.08f);
                    Handles.DrawDottedLine(origin, solver.Target.position, 5f);
                    Handles.SphereHandleCap(0, solver.Target.position, Quaternion.identity, targetSize, EventType.Repaint);
                }
                if (solver.PoleTarget && solver.PoleWeight > 0f)
                {
                    Handles.color = OpenIKPreferences.PoleColor.Value;
                    Handles.DrawDottedLine(origin, solver.PoleTarget.position, 5f);
                    Handles.DrawLine(origin, origin + solver.AimTransform.TransformDirection(solver.PoleAxis.normalized) * 0.3f);
                }
            }
            Handles.color = previous;
        }
    }
}
