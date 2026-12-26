using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>Inspector for a three-joint limb with one optional pole target.</summary>
    [CustomEditor(typeof(TwoBoneIKSolver))]
    public class TwoBoneIKSolverEditor : OpenIKSolverEditor
    {
        private static readonly string[] JointLabels = { "Root", "Middle", "End" };

        private readonly ObjectField[] _jointFields = new ObjectField[3];
        private readonly bool[] _jointBound = new bool[3];
        private SerializedProperty _joints;
        private SerializedProperty _poles;
        private ObjectField _poleTarget;
        private Button _create;
        private Slider _weight;
        private bool _poleBound;

        private TwoBoneIKSolver Solver => (TwoBoneIKSolver)target;

        // The joint and pole rows skip PropertyField, which would show each field's [Tooltip]. A row for a
        // missing array element creates the element when you assign it.
        protected override VisualElement CreateChainSection()
        {
            _joints = serializedObject.FindProperty("chainJoints");
            _poles = serializedObject.FindProperty("poles");
            var section = new VisualElement();
            section.Add(new PropertyField(serializedObject.FindProperty("target")));

            var jointsLabel = new Label("Joints");
            jointsLabel.AddToClassList("openik-label-row");
            section.Add(jointsLabel);
            for (int i = 0; i < JointLabels.Length; i++)
            {
                int index = i;
                ObjectField field = CreateTransformField(JointLabels[i]);
                field.AddToClassList(OpenIKEditorUI.IndentClass);
                field.RegisterValueChangedCallback(change => OnJointChanged(index, change.newValue as Transform));
                _jointFields[i] = field;
                section.Add(field);
            }

            var poleRow = new VisualElement();
            poleRow.AddToClassList(OpenIKEditorUI.RowClass);
            _poleTarget = CreateTransformField("Pole Target");
            _poleTarget.AddToClassList(OpenIKEditorUI.RowFieldClass);
            _poleTarget.RegisterValueChangedCallback(change => OnPoleTargetChanged(change.newValue as Transform));
            poleRow.Add(_poleTarget);
            _create = new Button(OnCreateClicked);
            _create.text = "Create";
            _create.tooltip = "Create a target on the side the limb bends toward.";
            _create.AddToClassList("openik-create-button");
            poleRow.Add(_create);
            section.Add(poleRow);

            _weight = OpenIKEditorUI.Aligned(new Slider("Weight", 0f, 1f));
            _weight.showInputField = true;
            _weight.value = 1f;
            _weight.AddToClassList(OpenIKEditorUI.IndentClass);
            _weight.RegisterValueChangedCallback(change => OnWeightChanged(change.newValue));
            section.Add(_weight);

            OpenIKEditorUI.Track(section, serializedObject, Refresh);
            Refresh();
            return section;
        }

        private static ObjectField CreateTransformField(string label)
        {
            var field = new ObjectField(label);
            field.objectType = typeof(Transform);
            field.allowSceneObjects = true;
            return OpenIKEditorUI.Aligned(field);
        }

        private Transform Middle
        {
            get
            {
                if (_joints.arraySize > 1)
                {
                    return _joints.GetArrayElementAtIndex(1).objectReferenceValue as Transform;
                }
                return null;
            }
        }

        private SerializedProperty Pole
        {
            get
            {
                if (_poles.arraySize > 0)
                {
                    return _poles.GetArrayElementAtIndex(0);
                }
                return null;
            }
        }

        private void Refresh()
        {
            for (int i = 0; i < _jointFields.Length; i++)
            {
                bool exists = i < _joints.arraySize;
                if (exists && !_jointBound[i])
                {
                    _jointFields[i].BindProperty(_joints.GetArrayElementAtIndex(i));
                }
                else if (!exists && _jointBound[i])
                {
                    _jointFields[i].Unbind();
                    _jointFields[i].SetValueWithoutNotify(null);
                }
                _jointBound[i] = exists;
            }

            Transform middle = Middle;
            SerializedProperty pole = Pole;
            if (pole != null)
            {
                SerializedProperty bendJoint = pole.FindPropertyRelative("bendJoint");
                if (bendJoint.objectReferenceValue != middle)
                {
                    bendJoint.objectReferenceValue = middle;
                    serializedObject.ApplyModifiedProperties();
                }
            }

            bool hasPole = pole != null;
            if (hasPole && !_poleBound)
            {
                _poleTarget.BindProperty(pole.FindPropertyRelative("target"));
                _weight.BindProperty(pole.FindPropertyRelative("weight"));
            }
            else if (!hasPole && _poleBound)
            {
                _poleTarget.Unbind();
                _weight.Unbind();
                _poleTarget.SetValueWithoutNotify(null);
                _weight.SetValueWithoutNotify(1f);
            }
            _poleBound = hasPole;

            bool hasTarget = hasPole && pole.FindPropertyRelative("target").objectReferenceValue != null;
            OpenIKEditorUI.SetVisible(_create, !hasTarget);
            _create.SetEnabled(middle != null);
        }

        private void OnJointChanged(int index, Transform joint)
        {
            // A row for an existing element is bound, and the binding stores the change.
            if (index < _joints.arraySize)
            {
                return;
            }

            int previousSize = _joints.arraySize;
            _joints.arraySize = 3;
            for (int i = previousSize; i < _joints.arraySize; i++)
            {
                _joints.GetArrayElementAtIndex(i).objectReferenceValue = null;
            }
            _joints.GetArrayElementAtIndex(index).objectReferenceValue = joint;
            serializedObject.ApplyModifiedProperties();
            Refresh();
        }

        private void OnPoleTargetChanged(Transform poleTarget)
        {
            if (Pole != null)
            {
                return;
            }
            CreatePole(poleTarget, _weight.value);
        }

        private void OnWeightChanged(float weight)
        {
            if (Pole != null)
            {
                return;
            }
            CreatePole(_poleTarget.value as Transform, weight);
        }

        private void OnCreateClicked()
        {
            Transform middle = Middle;
            if (middle == null)
            {
                return;
            }
            serializedObject.ApplyModifiedProperties();
            Transform created = PoleListElement.CreatePoleTarget(Solver, Solver.Target, Solver.ChainJoints, middle);
            SerializedProperty pole = Pole;
            if (pole != null)
            {
                pole.FindPropertyRelative("target").objectReferenceValue = created;
                serializedObject.ApplyModifiedProperties();
                Refresh();
            }
            else
            {
                CreatePole(created, _weight.value);
            }
        }

        private void CreatePole(Transform poleTarget, float weight)
        {
            _poles.arraySize = 1;
            SerializedProperty pole = _poles.GetArrayElementAtIndex(0);
            pole.FindPropertyRelative("bendJoint").objectReferenceValue = Middle;
            pole.FindPropertyRelative("target").objectReferenceValue = poleTarget;
            pole.FindPropertyRelative("weight").floatValue = weight;
            serializedObject.ApplyModifiedProperties();
            Refresh();
        }
    }
}
