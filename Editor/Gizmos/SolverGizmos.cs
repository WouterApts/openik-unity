using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace OpenIK.Editor
{
    public static class SolverGizmos
    {
        // Registered for the single-chain base type, so built-in and custom single-chain solvers all draw their chain.
        private static readonly List<PoleSection> Sections = new();

        // A fixed world size, like the joint spheres, so the cube does not grow when zooming out.
        private const float PoleGizmoSize = 0.08f;
        private const float JointGizmoSize = 0.08f;

        [DrawGizmo(GizmoType.Active | GizmoType.NonSelected | GizmoType.Selected)]
        private static void DrawSolverGizmo(SingleChainSolverBase solver, GizmoType gizmoType)
        {
            if (solver.GizmoMode == GizmoDrawMode.Always || Selection.activeTransform == solver.transform)
                DrawChain(solver.ChainJoints);
            DrawPoles(solver);
        }

        // A cube at each pole target and a dotted line from its bend joint, fading with Weight.
        // With the solver selected, a faint triangle shows the section each pole turns.
        private static void DrawPoles(SingleChainSolverBase solver)
        {
            bool selected = Selection.activeTransform == solver.transform;
            if (solver.GizmoMode == GizmoDrawMode.Always || selected)
                DrawPoles(solver.ChainJoints, solver.Poles, selected);
        }

        // With showSections, a faint triangle shows the section each pole turns.
        internal static void DrawPoles(IReadOnlyList<Transform> joints, IReadOnlyList<IKPole> poles, bool showSections, bool[] blocked = null)
        {
            if (poles.Count == 0)
                return;

            var prevZTest = Handles.zTest;
            Handles.zTest = CompareFunction.Always;

            Color poleColor = OpenIKPreferences.PoleColor.Value;
            float cubeSize = OpenIKPreferences.ScaledMarkerSize(PoleGizmoSize);
            foreach (IKPole pole in poles)
            {
                if (pole?.BendJoint == null || pole.Target == null || pole.Weight <= 0f)
                    continue;

                Vector3 polePosition = pole.Target.position;
                Handles.color = OpenIKPreferences.Faded(poleColor, Mathf.Lerp(0.25f, 1f, pole.Weight));
                Handles.DrawDottedLine(pole.BendJoint.position, polePosition, 4f);
                Handles.CubeHandleCap(0, polePosition, Quaternion.identity, cubeSize, EventType.Repaint);
            }

            if (showSections)
            {
                PoleSectionResolver.Resolve(joints, poles, Sections, null);
                Handles.color = OpenIKPreferences.Faded(poleColor, 0.08f);
                foreach (PoleSection section in Sections)
                {
                    if (poles[section.EntryIndex].Target == null || joints[section.Start] == null || joints[section.End] == null)
                        continue;
                    if (PoleSectionResolver.GetBlockedProblem(joints, section, blocked) != null)
                        continue;

                    Handles.DrawAAConvexPolygon(
                        joints[section.Start].position,
                        joints[section.Bend].position,
                        joints[section.End].position);
                }
            }

            Handles.zTest = prevZTest;
        }

        // Draws a sphere at each joint and a line along each segment. A dotted first segment marks a
        // fixed offset from a rigid junction, which cannot turn on its own. A highlighted chain is drawn
        // in a lighter shade of the chain color, and thicker.
        internal static void DrawChain(IReadOnlyList<Transform> joints, bool dottedFirstSegment = false, bool highlighted = false)
        {
            if (joints == null || joints.Count < 2) return;

            var prevZTest = Handles.zTest;
            Handles.zTest = CompareFunction.Always;
            if (highlighted)
            {
                Handles.color = OpenIKPreferences.ChainHighlightColor;
            }
            else
            {
                Handles.color = OpenIKPreferences.ChainColor.Value;
            }

            float thickness = highlighted ? 3f : 0f;
            float sphereSize = OpenIKPreferences.ScaledMarkerSize(JointGizmoSize);
            for (int i = 0; i < joints.Count; i++)
            {
                if (joints[i] == null) continue;
                Handles.SphereHandleCap(0, joints[i].position, Quaternion.identity, sphereSize, EventType.Repaint);
                if (i == 1 && dottedFirstSegment && joints[0] != null)
                    Handles.DrawDottedLine(joints[0].position, joints[1].position, 4f);
                else if (i > 0 && joints[i - 1] != null)
                    Handles.DrawLine(joints[i - 1].position, joints[i].position, thickness);
            }
            Handles.zTest = prevZTest;
        }
    }
}
