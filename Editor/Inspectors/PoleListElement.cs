using System;
using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // A solver's Poles foldout: collapsed by default, with a count in the header, a list of pole entries,
    // and one note when joint constraints make the poles best effort.
    internal sealed class PoleListElement : VisualElement
    {
        private const string BendJointField = "bendJoint";
        private const string TargetField = "target";
        private const string WeightField = "weight";

        private readonly SerializedObject _serializedObject;
        private readonly SerializedProperty _poles;
        private readonly List<PoleSection> _sections = new();
        // The rows the list has bound, which a refresh updates.
        private readonly List<PoleItem> _items = new();
        private readonly Func<IReadOnlyList<Transform>> _joints;
        private readonly Func<IReadOnlyList<IKPole>> _entries;
        private readonly Func<Transform> _target;
        private readonly Func<bool[]> _blocked;
        private readonly Foldout _foldout;
        private readonly HelpBox _multipleObjectsNote;
        private readonly ListView _list;
        private readonly HelpBox _constraintNote;

        // Without the optional functions, the list reads the chain, poles, and target of the
        // SingleChainSolverBase being inspected.
        internal PoleListElement(SerializedObject serializedObject, SerializedProperty poles,
            Func<IReadOnlyList<Transform>> joints = null, Func<IReadOnlyList<IKPole>> entries = null,
            Func<Transform> target = null, Func<bool[]> blocked = null)
        {
            _serializedObject = serializedObject;
            _poles = poles;
            _joints = joints;
            _entries = entries;
            _target = target;
            _blocked = blocked;

            _foldout = new Foldout();
            _foldout.value = poles.isExpanded;
            _foldout.RegisterValueChangedCallback(OnExpandedChanged);
            Toggle header = _foldout.Q<Toggle>(className: Foldout.toggleUssClassName);
            header.tooltip = poles.tooltip;
            Add(_foldout);

            _multipleObjectsNote = new HelpBox("Select one solver to edit poles.", HelpBoxMessageType.None);
            _foldout.Add(_multipleObjectsNote);

            _list = new ListView();
            _list.reorderable = true;
            _list.reorderMode = ListViewReorderMode.Animated;
            _list.showAddRemoveFooter = true;
            _list.showBorder = true;
            _list.showBoundCollectionSize = false;
            _list.virtualizationMethod = CollectionVirtualizationMethod.DynamicHeight;
            _list.makeItem = MakeItem;
            _list.bindItem = BindItem;
            _list.unbindItem = UnbindItem;
            _list.onAdd = _ => AddPole();
            _foldout.Add(_list);

            _constraintNote = new HelpBox("Joint limits take priority over poles. A constrained chain may not reach the target " +
                "or fully face its poles.", HelpBoxMessageType.Warning);
            _foldout.Add(_constraintNote);

            if (!serializedObject.isEditingMultipleObjects)
            {
                _list.BindProperty(poles);
            }
            OpenIKEditorUI.Track(this, serializedObject, Refresh);
            OpenIKEditorUI.RefreshEvery(this, RefreshFromScene);
            Refresh();
        }

        private SingleChainSolverBase Solver => (SingleChainSolverBase)_serializedObject.targetObject;

        private IReadOnlyList<Transform> Joints
        {
            get
            {
                if (_joints != null)
                {
                    return _joints();
                }
                return Solver.ChainJoints;
            }
        }

        private IReadOnlyList<IKPole> Entries
        {
            get
            {
                if (_entries != null)
                {
                    return _entries();
                }
                return Solver.Poles;
            }
        }

        private Transform SolverTarget
        {
            get
            {
                if (_target != null)
                {
                    return _target();
                }
                return Solver.Target;
            }
        }

        private void OnExpandedChanged(ChangeEvent<bool> change)
        {
            if (change.target != _foldout)
            {
                return;
            }
            _poles.isExpanded = change.newValue;
        }

        // Joints and constraints can change on other components, which tracking does not see.
        private void RefreshFromScene()
        {
            _serializedObject.UpdateIfRequiredOrScript();
            Refresh();
        }

        private void Refresh()
        {
            int count = _poles.arraySize;
            if (count > 0)
            {
                _foldout.text = $"Poles ({count})";
            }
            else
            {
                _foldout.text = "Poles";
            }

            bool multipleObjects = _serializedObject.isEditingMultipleObjects;
            OpenIKEditorUI.SetVisible(_multipleObjectsNote, multipleObjects);
            OpenIKEditorUI.SetVisible(_list, !multipleObjects);
            if (multipleObjects)
            {
                OpenIKEditorUI.SetVisible(_constraintNote, false);
                return;
            }

            IReadOnlyList<Transform> chain = Joints;
            PoleSectionResolver.Resolve(chain, Entries, _sections, null);
            bool constrained = count > 0 && PoleSectionResolver.HasConstrainedJoint(chain);
            OpenIKEditorUI.SetVisible(_constraintNote, constrained);
            foreach (PoleItem item in _items)
            {
                RefreshItem(item, chain);
            }
        }

        private VisualElement MakeItem()
        {
            var item = new PoleItem();
            item.BendJoint.RegisterValueChangedCallback(_ => OnBendJointChosen(item));
            item.Create.clicked += () => OnCreateClicked(item);
            return item;
        }

        private void BindItem(VisualElement element, int index)
        {
            var item = (PoleItem)element;
            if (index >= _poles.arraySize)
            {
                return;
            }
            item.Index = index;
            item.Element = _poles.GetArrayElementAtIndex(index);
            SerializedProperty target = item.Element.FindPropertyRelative(TargetField);
            SerializedProperty weight = item.Element.FindPropertyRelative(WeightField);
            item.Target.BindProperty(target);
            item.Weight.BindProperty(weight);
            item.Weight.tooltip = weight.tooltip;
            item.BendJoint.tooltip = item.Element.FindPropertyRelative(BendJointField).tooltip;
            _items.Add(item);
            RefreshItem(item, Joints);
        }

        private void UnbindItem(VisualElement element, int index)
        {
            var item = (PoleItem)element;
            item.Target.Unbind();
            item.Weight.Unbind();
            item.Element = null;
            _items.Remove(item);
        }

        private void RefreshItem(PoleItem item, IReadOnlyList<Transform> chain)
        {
            if (item.Element == null || item.Index >= _poles.arraySize)
            {
                return;
            }
            SerializedProperty bendJoint = item.Element.FindPropertyRelative(BendJointField);
            SerializedProperty target = item.Element.FindPropertyRelative(TargetField);
            RefreshBendJointChoices(item, chain, bendJoint.objectReferenceValue as Transform);

            bool hasTarget = target.objectReferenceValue != null;
            OpenIKEditorUI.SetVisible(item.Create, !hasTarget);
            item.Create.SetEnabled(bendJoint.objectReferenceValue != null);

            SetSectionLabel(item, chain);
        }

        // A dropdown of the chain's middle joints. A joint outside that range stays visible so the
        // problem is clear.
        private static void RefreshBendJointChoices(PoleItem item, IReadOnlyList<Transform> chain, Transform current)
        {
            var options = new List<Transform>();
            var labels = new List<string>();
            for (int i = 1; i < chain.Count - 1; i++)
            {
                if (chain[i] == null)
                {
                    continue;
                }
                options.Add(chain[i]);
                bool duplicate = HasDuplicateName(chain, i);
                if (duplicate)
                {
                    labels.Add($"{chain[i].name} ({i})");
                }
                else
                {
                    labels.Add(chain[i].name);
                }
            }

            int selected = options.IndexOf(current);
            if (selected < 0)
            {
                options.Insert(0, current);
                if (current == null)
                {
                    labels.Insert(0, "None");
                }
                else
                {
                    labels.Insert(0, $"{current.name} (not a middle joint)");
                }
                selected = 0;
            }

            item.BendOptions.Clear();
            item.BendOptions.AddRange(options);
            bool choicesChanged = item.BendJoint.choices == null || !item.BendJoint.choices.SequenceEqual(labels);
            if (choicesChanged)
            {
                item.BendJoint.choices = labels;
            }
            item.BendJoint.SetValueWithoutNotify(labels[selected]);
        }

        private void OnBendJointChosen(PoleItem item)
        {
            int chosen = item.BendJoint.index;
            if (item.Element == null || chosen < 0 || chosen >= item.BendOptions.Count)
            {
                return;
            }
            SerializedProperty bendJoint = item.Element.FindPropertyRelative(BendJointField);
            if (bendJoint.objectReferenceValue == item.BendOptions[chosen])
            {
                return;
            }
            bendJoint.objectReferenceValue = item.BendOptions[chosen];
            _serializedObject.ApplyModifiedProperties();
        }

        private void OnCreateClicked(PoleItem item)
        {
            if (item.Element == null)
            {
                return;
            }
            var bendJoint = item.Element.FindPropertyRelative(BendJointField).objectReferenceValue as Transform;
            if (bendJoint == null)
            {
                return;
            }
            item.Element.FindPropertyRelative(TargetField).objectReferenceValue = CreatePoleTarget(bendJoint);
            _serializedObject.ApplyModifiedProperties();
        }

        private void SetSectionLabel(PoleItem item, IReadOnlyList<Transform> chain)
        {
            foreach (PoleSection section in _sections)
            {
                if (section.EntryIndex != item.Index || chain[section.Start] == null || chain[section.End] == null)
                {
                    continue;
                }

                bool[] blocked = null;
                if (_blocked != null)
                {
                    blocked = _blocked();
                }
                string blockedProblem = PoleSectionResolver.GetBlockedProblem(chain, section, blocked);
                if (blockedProblem != null)
                {
                    item.Section.text = "Not used: section starts at or crosses a branch point.";
                    item.Section.tooltip = blockedProblem;
                    return;
                }

                item.Section.text = $"Section: {chain[section.Start].name} → {chain[section.End].name}";
                item.Section.tooltip = "The joints that turn together so the bend joint faces the pole.";
                return;
            }

            // An entry without a section has a setup problem. Show the reason on its own line.
            IReadOnlyList<IKPole> entries = Entries;
            string problem = null;
            if (item.Index < entries.Count)
            {
                problem = PoleSectionResolver.GetProblem(chain, entries, item.Index, _sections, out _);
            }
            if (problem != null)
            {
                item.Section.text = problem;
            }
            else
            {
                item.Section.text = "Not used.";
            }
            item.Section.tooltip = null;
        }

        // Adds an entry for the first middle joint without a pole, and creates its pole target.
        private void AddPole()
        {
            IReadOnlyList<Transform> chain = Joints;
            Transform bend = null;
            for (int i = 1; i < chain.Count - 1 && bend == null; i++)
            {
                if (chain[i] != null && !HasPoleFor(chain[i]))
                {
                    bend = chain[i];
                }
            }

            int index = _poles.arraySize;
            _poles.arraySize++;
            SerializedProperty element = _poles.GetArrayElementAtIndex(index);
            element.FindPropertyRelative(BendJointField).objectReferenceValue = bend;
            element.FindPropertyRelative(WeightField).floatValue = 1f;
            Transform target = null;
            if (bend != null)
            {
                target = CreatePoleTarget(bend);
            }
            element.FindPropertyRelative(TargetField).objectReferenceValue = target;
            _serializedObject.ApplyModifiedProperties();
            _list.schedule.Execute(() => _list.SetSelection(index));
        }

        private bool HasPoleFor(Transform joint)
        {
            for (int i = 0; i < _poles.arraySize; i++)
            {
                if (_poles.GetArrayElementAtIndex(i).FindPropertyRelative(BendJointField).objectReferenceValue == joint)
                {
                    return true;
                }
            }
            return false;
        }

        private Transform CreatePoleTarget(Transform bendJoint)
        {
            var owner = (Component)_serializedObject.targetObject;
            return CreatePoleTarget(owner, SolverTarget, Joints, bendJoint);
        }

        // Creates "<Bend Joint> Pole" next to the solver's target, one upper-segment length from the
        // bend joint, on the side the section bends toward.
        internal static Transform CreatePoleTarget(Component owner, Transform solverTarget, IReadOnlyList<Transform> chain,
            Transform bendJoint)
        {
            Transform parent;
            if (solverTarget != null)
            {
                parent = solverTarget.parent;
            }
            else
            {
                parent = owner.transform.parent;
            }

            var pole = new GameObject($"{bendJoint.name} Pole");
            Undo.RegisterCreatedObjectUndo(pole, "Create Pole Target");
            pole.transform.SetParent(parent, false);
            pole.transform.position = GetPolePosition(chain, bendJoint);
            return pole.transform;
        }

        private static Vector3 GetPolePosition(IReadOnlyList<Transform> chain, Transform bendJoint)
        {
            var sections = new List<PoleSection>();
            PoleSectionResolver.Resolve(chain, new[] { new IKPole(bendJoint, null) }, sections, null);
            if (sections.Count == 0)
            {
                return bendJoint.position + Vector3.forward;
            }

            PoleSection section = sections[0];
            Vector3 start = chain[section.Start].position;
            Vector3 bend = chain[section.Bend].position;
            Vector3 line = chain[section.End].position - start;
            float distance = Mathf.Max(Vector3.Distance(chain[section.Bend - 1].position, bend), 0.1f);
            if (line.sqrMagnitude < 1e-10f)
            {
                return bend + Vector3.forward * distance;
            }

            Vector3 axis = line.normalized;
            Vector3 direction = Vector3.ProjectOnPlane(bend - start, axis);
            var hinge = bendJoint.GetComponent<HingeIKJoint>();
            bool straight = direction.sqrMagnitude < 1e-8f;
            if (straight && hinge != null && hinge.jointIsEnabled)
            {
                // A straight section bends to the side a positive hinge angle moves the bend joint.
                direction = Vector3.Cross(axis, bendJoint.rotation * hinge.hingeAxis);
                if (hinge.hingeMaxAngle < -hinge.hingeMinAngle)
                {
                    direction = -direction;
                }
            }

            if (direction.sqrMagnitude < 1e-8f)
            {
                Vector3 reference = Vector3.right;
                if (Mathf.Abs(axis.y) < 0.99f)
                {
                    reference = Vector3.up;
                }
                direction = Vector3.Cross(axis, reference);
            }

            return bend + direction.normalized * distance;
        }

        private static bool HasDuplicateName(IReadOnlyList<Transform> chain, int index)
        {
            for (int i = 0; i < chain.Count; i++)
            {
                if (i != index && chain[i] != null && chain[i].name == chain[index].name)
                {
                    return true;
                }
            }
            return false;
        }

        // One pole entry: Bend Joint, Pole Target with a Create button, Weight, and the section it turns.
        private sealed class PoleItem : VisualElement
        {
            internal int Index;
            internal SerializedProperty Element;
            internal readonly List<Transform> BendOptions = new();
            internal readonly DropdownField BendJoint;
            internal readonly PropertyField Target;
            internal readonly Button Create;
            internal readonly Slider Weight;
            internal readonly Label Section;

            internal PoleItem()
            {
                AddToClassList("openik-list-item");

                BendJoint = OpenIKEditorUI.Aligned(new DropdownField("Bend Joint"));
                Add(BendJoint);

                var targetRow = new VisualElement();
                targetRow.AddToClassList(OpenIKEditorUI.RowClass);
                Target = new PropertyField();
                Target.label = "Pole Target";
                Target.AddToClassList(OpenIKEditorUI.RowFieldClass);
                targetRow.Add(Target);
                Create = new Button();
                Create.text = "Create";
                Create.tooltip = "Create a pole target on the side the section bends toward.";
                Create.AddToClassList("openik-create-button");
                targetRow.Add(Create);
                Add(targetRow);

                Weight = OpenIKEditorUI.Aligned(new Slider("Weight", 0f, 1f));
                Weight.showInputField = true;
                Add(Weight);

                Section = new Label();
                Section.AddToClassList(OpenIKEditorUI.MiniLabelClass);
                Add(Section);
            }
        }
    }
}
