using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // The Joints foldout of a FABRIK Chain. Joint 0 is the component's own transform and stays fixed above
    // the list. Only the stored joints after it can be edited or reordered.
    internal sealed class MultiFABRIKJointList : VisualElement
    {
        private const string ItemClass = "openik-joint-item";

        private readonly SerializedObject _serializedObject;
        private readonly MultiFABRIKChain _chain;
        private readonly SerializedProperty _joints;
        private readonly Foldout _foldout;
        private readonly ListView _list;
        private MultiFABRIKJunctionMode _labeledMode;
        private bool _playing;

        internal MultiFABRIKJointList(SerializedObject serializedObject)
        {
            _serializedObject = serializedObject;
            _chain = (MultiFABRIKChain)serializedObject.targetObject;
            _joints = serializedObject.FindProperty("joints");
            _labeledMode = _chain.Junction;

            _foldout = new Foldout();
            _foldout.value = true;
            _foldout.AddToClassList(OpenIKEditorUI.BoldFoldoutClass);
            Toggle header = _foldout.Q<Toggle>(className: Foldout.toggleUssClassName);
            header.tooltip = "The complete chain used by Multi FABRIK, in root-to-tip order. "
                + "Joint 0 is supplied by this component and stays in place.";
            Add(_foldout);

            var junction = new ObjectField("0 (Junction)");
            junction.objectType = typeof(Transform);
            junction.allowSceneObjects = true;
            junction.value = _chain.transform;
            junction.tooltip = MultiFABRIKEditorUtility.JunctionJointTooltip;
            junction.AddToClassList(ItemClass);
            junction.SetEnabled(false);
            _foldout.Add(junction);

            _list = new ListView();
            _list.reorderable = true;
            _list.reorderMode = ListViewReorderMode.Animated;
            _list.showAddRemoveFooter = true;
            _list.showBorder = true;
            _list.showBoundCollectionSize = false;
            _list.makeItem = MakeItem;
            _list.bindItem = BindItem;
            _list.unbindItem = UnbindItem;
            _list.makeNoneElement = MakeNoneElement;
            _list.onAdd = _ => AddJoint();
            _list.onRemove = _ => RemoveSelectedJoint();
            _foldout.Add(_list);
            _list.BindProperty(_joints);

            OpenIKEditorUI.Track(this, serializedObject, Refresh);
            OpenIKEditorUI.RefreshEvery(this, Refresh);
            Refresh();
        }

        // Adds an empty slot at the end. Extending the array would otherwise copy the last joint.
        internal void AddJoint()
        {
            int index = _joints.arraySize;
            _joints.arraySize++;
            _joints.GetArrayElementAtIndex(index).objectReferenceValue = null;
            _serializedObject.ApplyModifiedProperties();
            _list.schedule.Execute(() => _list.SetSelection(index));
        }

        // Removes a stored joint. Index 0 is runtime joint 1, the first one after the junction.
        internal void RemoveJoint(int index)
        {
            if (index < 0 || index >= _joints.arraySize)
            {
                return;
            }
            // Deleting a populated object reference otherwise just clears it.
            _joints.GetArrayElementAtIndex(index).objectReferenceValue = null;
            _joints.DeleteArrayElementAtIndex(index);
            _serializedObject.ApplyModifiedProperties();
            _list.ClearSelection();
        }

        private void RemoveSelectedJoint()
        {
            int index = _list.selectedIndex;
            if (index < 0)
            {
                index = _joints.arraySize - 1;
            }
            RemoveJoint(index);
        }

        private void Refresh()
        {
            _foldout.text = $"Joints ({_joints.arraySize + 1})";

            bool playing = Application.isPlaying;
            if (playing != _playing)
            {
                _playing = playing;
                _list.reorderable = !playing;
                _list.showAddRemoveFooter = !playing;
                _list.SetEnabled(!playing);
            }

            // The first stored joint is the Point junction's pivot, so its label follows the mode.
            MultiFABRIKJunctionMode mode = _chain.Junction;
            if (mode != _labeledMode)
            {
                _labeledMode = mode;
                _list.RefreshItems();
            }
        }

        private static VisualElement MakeItem()
        {
            var field = new PropertyField();
            field.AddToClassList(ItemClass);
            return field;
        }

        private void BindItem(VisualElement element, int index)
        {
            if (index >= _joints.arraySize)
            {
                return;
            }
            var field = (PropertyField)element;
            bool pivot = index == 0 && _chain.Junction == MultiFABRIKJunctionMode.Point;
            if (pivot)
            {
                field.label = "1 (Pivot)";
                OpenIKEditorUI.SetTooltip(field, MultiFABRIKEditorUtility.PivotTooltip);
            }
            else
            {
                field.label = (index + 1).ToString();
                OpenIKEditorUI.SetTooltip(field, "Next joint in root-to-tip order.");
            }
            field.BindProperty(_joints.GetArrayElementAtIndex(index));
        }

        private static void UnbindItem(VisualElement element, int index)
        {
            ((PropertyField)element).Unbind();
        }

        private static VisualElement MakeNoneElement()
        {
            var label = new Label("Add the next joint with +.");
            label.AddToClassList(OpenIKEditorUI.MiniLabelClass);
            return label;
        }
    }
}
