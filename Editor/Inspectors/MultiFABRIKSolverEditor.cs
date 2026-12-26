using System.Collections.Generic;
using System.Text;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEditorInternal;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>
    /// Shows the Multi FABRIK solver's Chains list, where chain components are dragged in and each chain's target,
    /// junction, Pull, and Pin are set, with the tree's setup problems below it.
    /// </summary>
    [CustomEditor(typeof(MultiFABRIKSolver))]
    public sealed class MultiFABRIKSolverEditor : OpenIKSolverEditor
    {
        private const string DropHint = "Drag FABRIK Chain components here, or the joints that hold them. "
            + "Dragging a joint adds the chains on it and below it.";
        private const string PullTooltip = "How strongly this chain pulls the joint it starts from, from 0 to 1.";
        private const string PinTooltip = "How strongly this chain resists the chains branching from its joints, from 0 to 1.";
        private const string NoPinTooltip = "No other chain branches from this chain's joints, so Pin has no effect.";

        private readonly List<MultiFABRIKChain> _chains = new();
        private readonly List<string> _problems = new();
        private readonly List<string> _own = new();
        private readonly List<string> _overlaps = new();
        private MultiFABRIKTree _tree;
        private bool _valid;
        private readonly Dictionary<MultiFABRIKChain, SerializedObject> _chainObjects = new();

        // The list shows its items in tree order, indented by depth, without changing the stored order.
        // Each row's item index in the stored list, and its depth in the tree.
        private readonly List<int> _order = new();
        private readonly List<int> _depths = new();
        private SerializedProperty _items;
        private Foldout _foldout;
        private ListView _list;
        private HelpBox _playModeNote;
        private VisualElement _messages;
        private readonly List<ChainRow> _rows = new();
        private string _orderKey;
        private string _messagesKey;
        private bool _playing;

        private MultiFABRIKSolver Solver => (MultiFABRIKSolver)target;

        private void OnDisable()
        {
            foreach (SerializedObject chainObject in _chainObjects.Values)
            {
                chainObject.Dispose();
            }
            _chainObjects.Clear();
        }

        protected override VisualElement CreateChainSection()
        {
            _items = serializedObject.FindProperty("chains");
            var section = new VisualElement();
            section.AddToClassList(OpenIKEditorUI.SpaceClass);

            _foldout = new Foldout();
            _foldout.value = _items.isExpanded;
            _foldout.AddToClassList(OpenIKEditorUI.BoldFoldoutClass);
            _foldout.Q<Toggle>(className: Foldout.toggleUssClassName).tooltip = DropHint;
            _foldout.RegisterValueChangedCallback(OnExpandedChanged);
            // Rows get the drop first, so a dragged chain can also fill one row's field.
            _foldout.RegisterCallback<DragUpdatedEvent>(OnDragUpdated);
            _foldout.RegisterCallback<DragPerformEvent>(OnDragPerform);
            section.Add(_foldout);

            // The rows follow the tree, so they cannot be reordered by dragging.
            _list = new ListView();
            _list.reorderable = false;
            _list.showAddRemoveFooter = true;
            _list.showBorder = true;
            _list.selectionType = SelectionType.Single;
            _list.virtualizationMethod = CollectionVirtualizationMethod.DynamicHeight;
            _list.itemsSource = _order;
            _list.makeItem = MakeRow;
            _list.bindItem = BindRow;
            _list.unbindItem = UnbindRow;
            _list.makeNoneElement = MakeNoneElement;
            _list.onAdd = _ => AddItem();
            _list.onRemove = _ => RemoveSelectedItem();
            _foldout.Add(_list);

            _playModeNote = new HelpBox("Change the Chains list outside Play mode. Scripts can use AddChain and RemoveChain to rebuild at runtime.",
                HelpBoxMessageType.Info);
            _foldout.Add(_playModeNote);

            _messages = new VisualElement();
            section.Add(_messages);

            OpenIKEditorUI.Track(section, serializedObject, Refresh);
            OpenIKEditorUI.RefreshEvery(section, RefreshFromScene);
            Refresh();
            return section;
        }

        protected override VisualElement CreateSolverSettings()
        {
            var section = new VisualElement();
            section.Add(new PropertyField(serializedObject.FindProperty("rootPin")));
            return section;
        }

        // The chain component's serialized fields, which this list and the chain Inspector both edit.
        internal SerializedObject ChainObject(MultiFABRIKChain chain)
        {
            bool found = _chainObjects.TryGetValue(chain, out SerializedObject chainObject);
            if (!found || chainObject.targetObject == null)
            {
                chainObject = new SerializedObject(chain);
                _chainObjects[chain] = chainObject;
            }
            return chainObject;
        }

        private void OnExpandedChanged(ChangeEvent<bool> change)
        {
            if (change.target != _foldout)
            {
                return;
            }
            _items.isExpanded = change.newValue;
        }

        // Other chains, their joints, and Play mode results change without an edit to the solver.
        private void RefreshFromScene()
        {
            serializedObject.UpdateIfRequiredOrScript();
            Refresh();
        }

        private void Refresh()
        {
            _tree = new MultiFABRIKTree();
            _valid = Solver.BuildTree(_chains, _tree, _problems);
            UpdateOrder();

            int count = _items.arraySize;
            if (count > 0)
            {
                _foldout.text = $"Chains ({count})";
            }
            else
            {
                _foldout.text = "Chains";
            }

            bool playing = Application.isPlaying;
            if (playing != _playing)
            {
                _playing = playing;
                _list.showAddRemoveFooter = !playing;
            }
            OpenIKEditorUI.SetVisible(_playModeNote, playing);

            string orderKey = OrderKey();
            if (orderKey != _orderKey)
            {
                _orderKey = orderKey;
                _list.RefreshItems();
            }
            else
            {
                foreach (ChainRow row in _rows)
                {
                    RefreshRow(row);
                }
            }

            RefreshMessages();
        }

        // Puts the listed chains in tree order, then the items that are not in the tree, such as empty
        // items and repeats, in stored order.
        private void UpdateOrder()
        {
            _order.Clear();
            _depths.Clear();
            var placed = new bool[_items.arraySize];
            for (int c = 0; c < _chains.Count; c++)
            {
                for (int i = 0; i < _items.arraySize; i++)
                {
                    bool match = !placed[i] && ChainOf(i) == _chains[c];
                    if (!match)
                    {
                        continue;
                    }
                    placed[i] = true;
                    _order.Add(i);
                    int depth = 0;
                    if (_valid)
                    {
                        depth = Depth(c);
                    }
                    _depths.Add(depth);
                    break;
                }
            }
            for (int i = 0; i < placed.Length; i++)
            {
                if (placed[i])
                {
                    continue;
                }
                _order.Add(i);
                _depths.Add(0);
            }
        }

        // Changes when rows must be bound again: a different order, depth, or chain in a row.
        private string OrderKey()
        {
            var key = new StringBuilder();
            for (int row = 0; row < _order.Count; row++)
            {
                MultiFABRIKChain chain = ChainOf(_order[row]);
                int id = 0;
                if (chain != null)
                {
                    id = chain.GetHashCode();
                }
                key.Append(_order[row]).Append(':').Append(_depths[row]).Append(':').Append(id).Append(';');
            }
            return key.ToString();
        }

        private MultiFABRIKChain ChainOf(int item)
        {
            if (item >= _items.arraySize)
            {
                return null;
            }
            return _items.GetArrayElementAtIndex(item).FindPropertyRelative("chain").objectReferenceValue as MultiFABRIKChain;
        }

        // The number of chains between the root and this chain.
        private int Depth(int treeIndex)
        {
            int depth = 0;
            for (int branch = _tree.Chains[treeIndex].BranchIndex; branch > 0; branch = _tree.Chains[_tree.Owners[branch]].BranchIndex)
            {
                depth++;
            }
            return depth;
        }

        private VisualElement MakeRow()
        {
            var row = new ChainRow();
            row.Target.RegisterValueChangedCallback(_ => InternalEditorUtility.RepaintAllViews());
            row.Junction.RegisterValueChangedCallback(change => OnJunctionChanged(row, change));
            return row;
        }

        private void BindRow(VisualElement element, int rowIndex)
        {
            var row = (ChainRow)element;
            if (rowIndex >= _order.Count || _order[rowIndex] >= _items.arraySize)
            {
                return;
            }
            row.Item = _order[rowIndex];
            row.SetDepth(_depths[rowIndex]);
            SerializedProperty item = _items.GetArrayElementAtIndex(row.Item);
            row.Chain.BindProperty(item.FindPropertyRelative("chain"));
            row.Pull.BindProperty(item.FindPropertyRelative("pull"));
            row.Pin.BindProperty(item.FindPropertyRelative("pin"));
            BindChainFields(row, ChainOf(row.Item));
            _rows.Add(row);
            RefreshRow(row);
        }

        private void UnbindRow(VisualElement element, int rowIndex)
        {
            var row = (ChainRow)element;
            row.Chain.Unbind();
            row.Pull.Unbind();
            row.Pin.Unbind();
            row.Target.Unbind();
            row.BoundChain = null;
            _rows.Remove(row);
        }

        // The Target field edits the chain component itself, not the solver's list item.
        private void BindChainFields(ChainRow row, MultiFABRIKChain chain)
        {
            row.BoundChain = chain;
            if (chain == null)
            {
                row.Target.Unbind();
                row.Target.SetValueWithoutNotify(null);
                row.Target.SetEnabled(false);
                return;
            }
            row.Target.BindProperty(ChainObject(chain).FindProperty("target"));
            row.Target.SetEnabled(true);
        }

        private void RefreshRow(ChainRow row)
        {
            if (row.Item >= _items.arraySize)
            {
                return;
            }
            SerializedProperty item = _items.GetArrayElementAtIndex(row.Item);
            SerializedProperty chainProperty = item.FindPropertyRelative("chain");
            var chain = chainProperty.objectReferenceValue as MultiFABRIKChain;
            if (chain != row.BoundChain)
            {
                BindChainFields(row, chain);
            }
            int treeIndex = -1;
            if (chain != null)
            {
                treeIndex = _chains.IndexOf(chain);
            }
            bool playing = Application.isPlaying;

            row.Chain.label = ChainLabel(chain);
            row.Chain.SetEnabled(!playing);
            ShowChainName(row.Chain, chainProperty);

            Transform joint = null;
            if (chain != null)
            {
                joint = chain.transform;
                row.Junction.SetValueWithoutNotify(chain.Junction);
            }
            else
            {
                row.Junction.SetValueWithoutNotify(MultiFABRIKJunctionMode.Rigid);
            }
            row.Junction.tooltip = MultiFABRIKEditorUtility.BranchModeTooltip(joint);
            row.Junction.SetEnabled(chain != null && !playing);

            bool active = chain != null && chain.enabled;
            string pullReason = null;
            if (treeIndex >= 0)
            {
                pullReason = PullDisabledReason(_chains, treeIndex, Solver.RootPin);
            }
            row.Pull.SetEnabled(active && pullReason == null);
            if (pullReason != null)
            {
                OpenIKEditorUI.SetTooltip(row.Pull, pullReason);
            }
            else
            {
                OpenIKEditorUI.SetTooltip(row.Pull, PullTooltip);
            }

            bool branches = treeIndex >= 0 && HasOwnedBranches(_chains, treeIndex);
            row.Pin.SetEnabled(active && branches);
            if (branches)
            {
                OpenIKEditorUI.SetTooltip(row.Pin, PinTooltip);
            }
            else
            {
                OpenIKEditorUI.SetTooltip(row.Pin, NoPinTooltip);
            }

            string status = Status(chain, out bool problem);
            OpenIKEditorUI.SetVisible(row.Status, status != null);
            OpenIKEditorUI.SetVisible(row.StatusIcon, problem);
            if (status != null)
            {
                row.StatusText.text = status;
            }
            if (problem)
            {
                row.Status.tooltip = string.Join("\n", _own);
            }
            else
            {
                row.Status.tooltip = null;
            }
        }

        private static string ChainLabel(MultiFABRIKChain chain)
        {
            if (chain == null)
            {
                return "Empty";
            }
            if (string.IsNullOrEmpty(chain.ChainName))
            {
                return chain.name;
            }
            return chain.ChainName;
        }

        // The field keeps Unity's reference editing, picker, and prefab menus. Only its text changes, to the
        // chain's GameObject name without the component type.
        private static void ShowChainName(ObjectField field, SerializedProperty property)
        {
            if (property.hasMultipleDifferentValues)
            {
                return;
            }
            var chain = property.objectReferenceValue as MultiFABRIKChain;
            // Keep Unity's message for a missing component reference.
#if UNITY_6000_4_OR_NEWER
            bool isMissingReference = chain == null && property.objectReferenceEntityIdValue.IsValid();
#else
            bool isMissingReference = chain == null && property.objectReferenceInstanceIDValue != 0;
#endif
            if (isMissingReference)
            {
                return;
            }
            Label display = field.Q<Label>(className: "unity-object-field-display__label");
            if (display == null)
            {
                return;
            }
            string text = "None (FABRIK Chain)";
            if (chain != null)
            {
                text = chain.name;
            }
            if (display.text != text)
            {
                display.text = text;
            }
        }

        // The mode belongs to the chain's joint, so changing it sets every chain there. The tree reads it
        // when it is built, so it cannot change on a running solver.
        private void OnJunctionChanged(ChainRow row, ChangeEvent<System.Enum> change)
        {
            if (row.BoundChain == null)
            {
                return;
            }
            MultiFABRIKEditorUtility.SetJunction(row.BoundChain.transform, (MultiFABRIKJunctionMode)change.newValue);
            Refresh();
        }

        // The line below an item: its setup problem, or its latest result in Play mode. Null when
        // there is nothing to show.
        private string Status(MultiFABRIKChain chain, out bool problem)
        {
            problem = false;
            if (chain == null)
            {
                return "Assign a chain or remove this item.";
            }
            MultiFABRIKEditorUtility.ProblemsFor(chain, _problems, _own);
            if (_own.Count > 0)
            {
                problem = true;
                if (_own.Count == 1)
                {
                    return "Setup problem: hover for details.";
                }
                return $"{_own.Count} setup problems: hover for details.";
            }
            if (!Application.isPlaying)
            {
                return null;
            }
            MultiFABRIKChainResult result = chain.LastResult;
            if (!result.HasTarget)
            {
                return "No active target";
            }
            string state = "unreached";
            if (result.Converged)
            {
                state = "converged";
            }
            return $"Error {result.Error:0.####}, {state}";
        }

        private void RefreshMessages()
        {
            var messages = new List<(string Text, HelpBoxMessageType Type)>();
            foreach (string problem in _problems)
            {
                messages.Add((problem, HelpBoxMessageType.Error));
            }
            for (int i = 0; i < _chains.Count; i++)
            {
                if (HasUnpinnedTarget(_chains, i, Solver.GetPin(_chains[i])))
                {
                    messages.Add(($"{_chains[i].ChainName}: Pin is 0 and other chains branch from this target's tip. "
                        + "Their pull can keep this tip away from its own target.", HelpBoxMessageType.Warning));
                }
            }
            MultiFABRIKEditorUtility.FindOverlaps(Solver, _chains, _overlaps);
            foreach (string overlap in _overlaps)
            {
                messages.Add((overlap, HelpBoxMessageType.Warning));
            }

            var key = new StringBuilder();
            foreach ((string text, HelpBoxMessageType type) in messages)
            {
                key.Append(type).Append(text).Append('\n');
            }
            string messagesKey = key.ToString();
            if (messagesKey == _messagesKey)
            {
                return;
            }
            _messagesKey = messagesKey;
            _messages.Clear();
            foreach ((string text, HelpBoxMessageType type) in messages)
            {
                _messages.Add(new HelpBox(text, type));
            }
        }

        private void AddItem()
        {
            // Unity copies the preceding item when it extends a list.
            int index = _items.arraySize;
            _items.arraySize++;
            SerializedProperty item = _items.GetArrayElementAtIndex(index);
            item.FindPropertyRelative("chain").objectReferenceValue = null;
            item.FindPropertyRelative("pull").floatValue = 1f;
            item.FindPropertyRelative("pin").floatValue = 0f;
            serializedObject.ApplyModifiedProperties();
            Refresh();
            int row = _order.IndexOf(index);
            if (row >= 0)
            {
                _list.SetSelection(row);
            }
        }

        private void RemoveSelectedItem()
        {
            int row = _list.selectedIndex;
            if (row < 0 || row >= _order.Count)
            {
                return;
            }
            _items.DeleteArrayElementAtIndex(_order[row]);
            serializedObject.ApplyModifiedProperties();
            _list.ClearSelection();
            Refresh();
        }

        private void OnDragUpdated(DragUpdatedEvent dragEvent)
        {
            if (Application.isPlaying)
            {
                return;
            }
            List<MultiFABRIKChain> dropped = MultiFABRIKEditorUtility.ChainsIn(DragAndDrop.objectReferences);
            if (dropped.Count == 0)
            {
                return;
            }
            DragAndDrop.visualMode = DragAndDropVisualMode.Copy;
            dragEvent.StopPropagation();
        }

        // Adds the chains in the dropped objects to the list.
        private void OnDragPerform(DragPerformEvent dragEvent)
        {
            if (Application.isPlaying)
            {
                return;
            }
            List<MultiFABRIKChain> dropped = MultiFABRIKEditorUtility.ChainsIn(DragAndDrop.objectReferences);
            if (dropped.Count == 0)
            {
                return;
            }
            DragAndDrop.AcceptDrag();
            serializedObject.ApplyModifiedProperties();
            MultiFABRIKEditorUtility.AddToSolver(Solver, dropped);
            serializedObject.Update();
            _foldout.value = true;
            Refresh();
            dragEvent.StopPropagation();
        }

        private static VisualElement MakeNoneElement()
        {
            var label = new Label("Drag chains here.");
            label.AddToClassList(OpenIKEditorUI.MiniLabelClass);
            return label;
        }

        internal static bool HasOwnedBranches(IReadOnlyList<MultiFABRIKChain> chains, int index)
        {
            if (index >= chains.Count)
            {
                return false;
            }
            for (int c = 0; c < chains.Count; c++)
            {
                for (int j = 1; j < chains[index].Joints.Count; j++)
                {
                    if (c != index && chains[c].transform == chains[index].Joints[j])
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        internal static bool HasUnpinnedTarget(IReadOnlyList<MultiFABRIKChain> chains, int index, float pin)
        {
            MultiFABRIKChain chain = chains[index];
            if (!chain.Enabled || chain.Target == null || pin > 0f || chain.Joints.Count < 2)
            {
                return false;
            }
            Transform tip = chain.Joints[chain.Joints.Count - 1];
            foreach (MultiFABRIKChain other in chains)
            {
                if (other.transform == tip)
                {
                    return true;
                }
            }
            return false;
        }

        internal static string PullDisabledReason(IReadOnlyList<MultiFABRIKChain> chains, int index, float rootPin)
        {
            if (index >= chains.Count)
            {
                return null;
            }
            if (!chains[index].Enabled)
            {
                return "Disabled chains do not pull the joint they start from.";
            }
            Transform root = chains[0].transform;
            if (rootPin < 1f || chains[index].transform != root)
            {
                return null;
            }
            if (chains[index].Junction == MultiFABRIKJunctionMode.Point)
            {
                return "Root Pin is 1, so the common attachment is fixed. Point roots keep their incoming local reference frame.";
            }
            int rootChains = 0;
            foreach (MultiFABRIKChain chain in chains)
            {
                if (chain.transform == root)
                {
                    rootChains++;
                }
            }
            if (rootChains > 1)
            {
                return "Root Pin is 1, so this shared root keeps its position and rotation.";
            }
            return null;
        }

        // One item of the Chains list: the chain, its target and junction, its Pull and Pin, and a status line.
        private sealed class ChainRow : VisualElement
        {
            internal int Item;
            internal MultiFABRIKChain BoundChain;
            internal readonly VisualElement Guides;
            internal readonly ObjectField Chain;
            internal readonly ObjectField Target;
            internal readonly EnumField Junction;
            internal readonly PropertyField Pull;
            internal readonly PropertyField Pin;
            internal readonly VisualElement Status;
            internal readonly Image StatusIcon;
            internal readonly Label StatusText;

            internal ChainRow()
            {
                AddToClassList("openik-list-item");
                AddToClassList("openik-tree-row");

                Guides = new VisualElement();
                Guides.AddToClassList("openik-tree-guides");
                Add(Guides);

                var content = new VisualElement();
                content.AddToClassList("openik-tree-content");
                Add(content);

                Chain = OpenIKEditorUI.Aligned(new ObjectField(" "));
                Chain.objectType = typeof(MultiFABRIKChain);
                Chain.allowSceneObjects = true;
                Chain.AddToClassList("openik-chain-name");
                Chain.labelElement.tooltip = "The FABRIK Chain component. Select it to edit its joints, tolerance, and poles.";
                content.Add(Chain);

                Target = OpenIKEditorUI.Aligned(new ObjectField("Target"));
                Target.objectType = typeof(Transform);
                Target.allowSceneObjects = true;
                Target.tooltip = "Optional position target for the chain's tip.";
                content.Add(Target);

                Junction = OpenIKEditorUI.Aligned(new EnumField("Junction Mode", MultiFABRIKJunctionMode.Rigid));
                content.Add(Junction);

                Pull = new PropertyField();
                Pull.label = "Pull";
                content.Add(Pull);

                Pin = new PropertyField();
                Pin.label = "Pin";
                content.Add(Pin);

                Status = new VisualElement();
                Status.AddToClassList(OpenIKEditorUI.RowClass);
                StatusIcon = new Image();
                StatusIcon.image = EditorGUIUtility.IconContent("console.erroricon.sml").image;
                StatusIcon.AddToClassList("openik-status-icon");
                Status.Add(StatusIcon);
                StatusText = new Label();
                StatusText.AddToClassList(OpenIKEditorUI.MiniLabelClass);
                Status.Add(StatusText);
                content.Add(Status);
            }

            // One faint vertical guide per level, so rows show the tree's shape.
            internal void SetDepth(int depth)
            {
                Guides.Clear();
                for (int level = 0; level < depth; level++)
                {
                    var guide = new VisualElement();
                    guide.AddToClassList("openik-tree-guide");
                    var line = new VisualElement();
                    line.AddToClassList("openik-tree-guide-line");
                    guide.Add(line);
                    Guides.Add(guide);
                }
            }
        }
    }
}
