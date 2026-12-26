using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    [CustomEditor(typeof(LegGrounder))]
    public sealed class LegGrounderEditor : UnityEditor.Editor
    {
        public override VisualElement CreateInspectorGUI()
        {
            var grounder = (LegGrounder)target;
            VisualElement root = OpenIKEditorUI.CreateRoot();
            AddFields(root, "weight", "updateMode");
            root.Add(OpenIKEditorUI.Header("Rig"));
            AddFields(root, "root", "hips");
            SerializedProperty legs = serializedObject.FindProperty("legs");
            var legList = new PropertyField(legs);
            OpenIKEditorUI.SetUpNewItems(legList, legs, SetUpNewLeg);
            root.Add(legList);

            var calibrate = new Button(() => Calibrate(grounder));
            calibrate.text = "Calibrate Feet";
            calibrate.tooltip = "Measures each leg's Ankle Height and Foot Rotation. Stand the character flat on the Root plane first.";
            root.Add(calibrate);
            var setup = new HelpBox(string.Empty, HelpBoxMessageType.Warning);
            root.Add(setup);
            var calibration = new HelpBox("Stand the character flat on the Root plane, then click Calibrate Feet. Check the sole outlines in the Scene view and adjust each leg's sole settings to fit.", HelpBoxMessageType.Info);
            root.Add(calibration);

            root.Add(OpenIKEditorUI.Header("Ground"));
            AddFields(root, "groundLayers", "maxStepHeight", "maxFootAngle");
            root.Add(OpenIKEditorUI.Header("Foot Motion"));
            AddFields(root, "footSmoothTime", "maxToeLift", "footLockStrength", "footLockReleaseTime");

            root.Add(OpenIKEditorUI.Header("Contact"));
            AddFields(root, "contactSource");
            var curves = new VisualElement();
            AddFields(curves, "animator");
            var curveNote = new HelpBox(string.Empty, HelpBoxMessageType.Warning);
            curves.Add(curveNote);
            var createCurves = new Button(() => ContactCurvesWindow.Open(grounder));
            createCurves.text = "Create Contact Curves";
            createCurves.tooltip = "Adds a curve for every foot to the clips of the Animator Controller: 1 while the foot is planted, 0 while it swings.";
            curves.Add(createCurves);
            root.Add(curves);
            AddFields(root, "plantedClearance", "swingClearance");

            root.Add(OpenIKEditorUI.Header("Step Anticipation"));
            AddFields(root, "lookAheadTime");
            root.Add(OpenIKEditorUI.Header("Hips"));
            AddFields(root, "hipsSmoothTime", "hipsMotionSmoothTime", "maxHipsDrop", "slopeLookAhead", "uphillLead");

            var advanced = new Foldout { text = "Advanced", value = false, viewDataKey = "OpenIK.LegGrounder.Advanced" };
            advanced.AddToClassList(OpenIKEditorUI.BoldFoldoutClass);
            AddFields(advanced, "maxSupportSpeed", "maxLegExtension", "trailingStart", "fullyTrailing", "swingSpeed");
            root.Add(advanced);

            // Shown only in Play mode, where the leg values exist.
            var statusSection = new VisualElement();
            statusSection.Add(OpenIKEditorUI.Header("Status"));
            var contactNote = new HelpBox("Contact Weight runs from 0 (swinging) to 1 (planted). Supported means that the sole found ground. If planted feet slide, raise Foot Lock Strength.", HelpBoxMessageType.Info);
            statusSection.Add(contactNote);
            var status = new HelpBox(string.Empty, HelpBoxMessageType.None);
            statusSection.Add(status);
            root.Add(statusSection);
            void Refresh()
            {
                if (grounder == null)
                {
                    return;
                }
                bool valid = grounder.ValidateSetup(out string message);
                setup.text = message;
                OpenIKEditorUI.SetVisible(setup, !valid);
                calibrate.SetEnabled(valid && !Application.isPlaying);
                bool needsCalibration = false;
                foreach (LegGrounder.Leg leg in grounder.Legs)
                {
                    if (leg != null && !leg.IsCalibrated)
                    {
                        needsCalibration = true;
                    }
                }
                OpenIKEditorUI.SetVisible(calibration, needsCalibration);
                bool usesCurves = grounder.ContactSource == ContactSource.ContactCurves;
                OpenIKEditorUI.SetVisible(curves, usesCurves);
                if (usesCurves)
                {
                    string curveProblem = ContactCurveWriter.Problem(grounder);
                    createCurves.SetEnabled(curveProblem == null && !Application.isPlaying);
                    string note = curveProblem ?? ContactCurveWriter.MissingParameter(grounder);
                    // The warning about the setup already names its problem.
                    curveNote.text = valid ? note : null;
                    OpenIKEditorUI.SetVisible(curveNote, !string.IsNullOrEmpty(curveNote.text));
                }
                OpenIKEditorUI.SetVisible(statusSection, Application.isPlaying);
                if (Application.isPlaying)
                {
                    string value = string.Empty;
                    for (int i = 0; i < grounder.Legs.Count; i++)
                    {
                        LegGrounder.Leg leg = grounder.Legs[i];
                        if (leg == null)
                        {
                            continue;
                        }
                        string support = leg.HasSupport ? "supported" : "no support";
                        if (value.Length > 0)
                        {
                            value += "\n";
                        }
                        value += $"Leg {i + 1}: Contact Weight {leg.ContactWeight:0.00}, {support}";
                    }
                    status.text = value;
                }
            }
            OpenIKEditorUI.Track(root, serializedObject, () => { Refresh(); SceneView.RepaintAll(); });
            OpenIKEditorUI.RefreshEvery(root, Refresh);
            Refresh();
            return root;
        }

        private void AddFields(VisualElement parent, params string[] names)
        {
            foreach (string name in names)
            {
                parent.Add(new PropertyField(serializedObject.FindProperty(name)));
            }
        }

        // A new leg starts with the default settings and the sole size of the leg above it.
        private static void SetUpNewLeg(SerializedProperty leg, SerializedProperty previous)
        {
            var settings = new LegGrounder.Leg();
            if (previous != null)
            {
                settings.heelLength = previous.FindPropertyRelative("heelLength").floatValue;
                settings.toeLength = previous.FindPropertyRelative("toeLength").floatValue;
                settings.width = previous.FindPropertyRelative("width").floatValue;
                settings.animateKneePole = previous.FindPropertyRelative("animateKneePole").boolValue;
            }
            leg.boxedValue = settings;
        }

        private void Calibrate(LegGrounder grounder)
        {
            Undo.RecordObject(grounder, "Calibrate feet");
            grounder.CalibrateFeet();
            PrefabUtility.RecordPrefabInstancePropertyModifications(grounder);
            EditorUtility.SetDirty(grounder);
            serializedObject.Update();
            SceneView.RepaintAll();
        }

        [DrawGizmo(GizmoType.Selected | GizmoType.Active)]
        private static void DrawFeet(LegGrounder grounder, GizmoType type)
        {
            Transform basis = grounder.Root != null ? grounder.Root : grounder.transform;
            Color previous = Handles.color;
            foreach (LegGrounder.Leg leg in grounder.Legs)
            {
                if (leg == null || leg.solver == null || leg.solver.ChainJoints.Count < 2)
                {
                    continue;
                }
                Transform ankle = leg.solver.ChainJoints[leg.solver.ChainJoints.Count - 1];
                if (ankle == null)
                {
                    continue;
                }
                Quaternion rotation = Quaternion.Euler(leg.footRotation);
                Vector3 FootPoint(float x, float z)
                {
                    return ankle.TransformPoint(rotation * new Vector3(x, -leg.ankleHeight, z));
                }
                float halfWidth = leg.width * 0.5f;
                Vector3 heelLeft = FootPoint(-halfWidth, -leg.heelLength);
                Vector3 heelRight = FootPoint(halfWidth, -leg.heelLength);
                Vector3 toeLeft = FootPoint(-halfWidth, leg.toeLength);
                Vector3 toeRight = FootPoint(halfWidth, leg.toeLength);
                Handles.color = OpenIKPreferences.SoleColor.Value;
                Handles.DrawLine(heelLeft, heelRight);
                Handles.DrawLine(heelRight, toeRight);
                Handles.DrawLine(toeRight, toeLeft);
                Handles.DrawLine(toeLeft, heelLeft);
                Handles.DrawLine(FootPoint(0f, -leg.heelLength), FootPoint(0f, leg.toeLength));
                Vector3 sole = FootPoint(0f, 0f);
                Handles.DrawDottedLine(ankle.position, sole, 3f);
                float scale = ankle.TransformVector(rotation * Vector3.forward).magnitude;
                float arrowLength = Mathf.Max(0.05f, leg.toeLength * scale);
                Handles.ArrowHandleCap(0, sole, ankle.rotation * rotation, arrowLength, EventType.Repaint);
                Handles.color = new Color(0.5f, 0.5f, 0.5f, 0.7f);
                Vector3 planePoint = sole - basis.up * Vector3.Dot(sole - basis.position, basis.up);
                Handles.DrawWireDisc(planePoint, basis.up, arrowLength);
            }
            Handles.color = previous;
        }
    }

    [CustomPropertyDrawer(typeof(LegGrounder.Leg))]
    public sealed class GrounderLegDrawer : PropertyDrawer
    {
        public override VisualElement CreatePropertyGUI(SerializedProperty property)
        {
            var root = new VisualElement();
            SerializedProperty solver = property.FindPropertyRelative("solver");
            SerializedProperty contactSource = property.serializedObject.FindProperty("contactSource");
            root.Add(new PropertyField(solver));
            root.Add(new PropertyField(property.FindPropertyRelative("toes")));
            var kneePole = new PropertyField(property.FindPropertyRelative("animateKneePole"));
            root.Add(kneePole);
            var contactParameter = new PropertyField(property.FindPropertyRelative("contactParameter"));
            root.Add(contactParameter);

            // Animate Knee Pole only works on Two Bone solvers, and Contact Parameter is only read with Contact Curves.
            void Refresh()
            {
                if (root.panel == null)
                {
                    return;
                }
                bool isTwoBone = solver.objectReferenceValue as TwoBoneIKSolver != null;
                bool usesCurves = contactSource.enumValueIndex == (int)ContactSource.ContactCurves;
                OpenIKEditorUI.SetVisible(kneePole, isTwoBone);
                OpenIKEditorUI.SetVisible(contactParameter, usesCurves);
            }
            OpenIKEditorUI.Track(root, property.serializedObject, Refresh);
            root.RegisterCallback<AttachToPanelEvent>(_ => Refresh());
            var sole = new Foldout { text = "Sole", value = true };
            string[] soleFields = { "ankleHeight", "heelLength", "toeLength", "width", "footRotation" };
            foreach (string name in soleFields)
            {
                sole.Add(new PropertyField(property.FindPropertyRelative(name)));
            }
            root.Add(sole);
            return root;
        }
    }
}
