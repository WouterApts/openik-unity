using System.Collections.Generic;
using System.Text;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>Shows one FABRIK Chain of a Multi FABRIK Solver: its solver, its junction, its target, joints, and poles, and its solving settings.</summary>
    [CustomEditor(typeof(MultiFABRIKChain))]
    public sealed class MultiFABRIKChainEditor : UnityEditor.Editor
    {
        private readonly List<MultiFABRIKChain> _chains = new();
        private readonly List<string> _problems = new();
        private readonly List<string> _own = new();
        private MultiFABRIKTree _tree;
        private MultiFABRIKSolver _solver;
        private bool _valid;
        private int _index;

        private HelpBox _notListed;
        private Button _addToSolver;
        private MultiFABRIKSolver _parentSolver;
        private ObjectField _solverField;
        private InfoField _place;
        private HelpBox _playModeNote;
        private EnumField _junction;
        private HelpBox _modeDescription;
        private VisualElement _messages;
        private string _messagesKey;
        private Label _result;

        private MultiFABRIKChain Chain => (MultiFABRIKChain)target;

        public override VisualElement CreateInspectorGUI()
        {
            VisualElement root = OpenIKEditorUI.CreateRoot();
            RefreshTree();

            // The solver this chain belongs to, and the chain's place in the tree.
            _notListed = new HelpBox("Not in a Multi FABRIK Solver's Chains list. Drag this component into the list on the solver.",
                HelpBoxMessageType.Warning);
            root.Add(_notListed);
            _addToSolver = new Button(AddToParentSolver);
            root.Add(_addToSolver);
            _solverField = OpenIKEditorUI.Aligned(new ObjectField("Solver"));
            _solverField.objectType = typeof(MultiFABRIKSolver);
            _solverField.allowSceneObjects = true;
            _solverField.tooltip = "The Multi FABRIK Solver whose Chains list holds this chain. It holds this chain's Pull and Pin, "
                + "Root Pin, and the solving settings.";
            _solverField.SetEnabled(false);
            root.Add(_solverField);
            _place = new InfoField(" ");
            _place.UseMiniText();
            root.Add(_place);

            var chainName = new PropertyField(serializedObject.FindProperty("chainName"), "Name");
            OpenIKEditorUI.SetTooltip(chainName, "The chain's name in the inspectors and setup messages.");
            root.Add(chainName);

            root.Add(OpenIKEditorUI.Header("Chain"));
            root.Add(new PropertyField(serializedObject.FindProperty("target")));
            root.Add(new MultiFABRIKJointList(serializedObject));
            _playModeNote = new HelpBox("Change joints outside Play mode. Scripts can use AddChain and RemoveChain to rebuild at runtime.",
                HelpBoxMessageType.Info);
            root.Add(_playModeNote);
            root.Add(new PoleListElement(serializedObject, serializedObject.FindProperty("poles"),
                () => Chain.Joints, () => Chain.Poles, () => Chain.Target, Blocked));

            // The mode belongs to this joint, so changing it sets every chain on it.
            _junction = OpenIKEditorUI.Aligned(new EnumField("Junction Mode", Chain.Junction));
            _junction.tooltip = MultiFABRIKEditorUtility.BranchModeTooltip(Chain.transform);
            _junction.AddToClassList(OpenIKEditorUI.SpaceClass);
            _junction.RegisterValueChangedCallback(OnJunctionChanged);
            root.Add(_junction);
            _modeDescription = new HelpBox(string.Empty, HelpBoxMessageType.Info);
            root.Add(_modeDescription);

            root.Add(OpenIKEditorUI.Header("Solving"));
            root.Add(new PropertyField(serializedObject.FindProperty("tolerance")));
            var singularity = new PropertyField(serializedObject.FindProperty("useSingularityHandling"), "Singularity Handling");
            OpenIKEditorUI.SetTooltip(singularity, "Help a nearly straight chain bend toward a target aligned with it.");
            root.Add(singularity);

            _messages = new VisualElement();
            root.Add(_messages);
            _result = new Label();
            _result.AddToClassList(OpenIKEditorUI.MiniLabelClass);
            root.Add(_result);

            OpenIKEditorUI.Track(root, serializedObject, Refresh);
            OpenIKEditorUI.RefreshEvery(root, RefreshFromScene);
            Refresh();
            return root;
        }

        private bool[] Blocked()
        {
            if (_valid && _index >= 0)
            {
                return _tree.Chains[_index].Blocked;
            }
            return null;
        }

        private void RefreshTree()
        {
            _solver = MultiFABRIKEditorUtility.FindSolver(Chain);
            _chains.Clear();
            _problems.Clear();
            _valid = false;
            _index = -1;
            if (_solver == null)
            {
                return;
            }
            _tree = new MultiFABRIKTree();
            _valid = _solver.BuildTree(_chains, _tree, _problems);
            _index = _chains.IndexOf(Chain);
        }

        // The solver, other chains, and Play mode results can change without an edit to this component.
        private void RefreshFromScene()
        {
            serializedObject.UpdateIfRequiredOrScript();
            Refresh();
        }

        private void Refresh()
        {
            RefreshTree();
            bool playing = Application.isPlaying;
            bool listed = _solver != null;

            OpenIKEditorUI.SetVisible(_notListed, !listed);
            _parentSolver = null;
            if (!listed)
            {
                _parentSolver = Chain.GetComponentInParent<MultiFABRIKSolver>(true);
            }
            bool canAdd = _parentSolver != null;
            OpenIKEditorUI.SetVisible(_addToSolver, canAdd);
            if (canAdd)
            {
                _addToSolver.text = $"Add to the Multi FABRIK Solver on {_parentSolver.name}";
            }
            _addToSolver.SetEnabled(!playing);

            OpenIKEditorUI.SetVisible(_solverField, listed);
            OpenIKEditorUI.SetVisible(_place, listed);
            if (listed)
            {
                _solverField.SetValueWithoutNotify(_solver);
                _place.SetValueWithoutNotify(Place());
            }

            OpenIKEditorUI.SetVisible(_playModeNote, playing);
            _junction.SetEnabled(!playing);
            _junction.SetValueWithoutNotify(Chain.Junction);
            if (Chain.Junction == MultiFABRIKJunctionMode.Point)
            {
                _modeDescription.text = MultiFABRIKEditorUtility.PointModeDescription;
            }
            else
            {
                _modeDescription.text = MultiFABRIKEditorUtility.RigidModeDescription;
            }

            RefreshMessages();

            OpenIKEditorUI.SetVisible(_result, playing);
            if (playing)
            {
                MultiFABRIKChainResult result = Chain.LastResult;
                if (result.HasTarget)
                {
                    string state = "Unreached";
                    if (result.Converged)
                    {
                        state = "Converged";
                    }
                    _result.text = $"Error: {result.Error:G4}  {state}";
                }
                else
                {
                    _result.text = "No active target";
                }
            }
        }

        private void RefreshMessages()
        {
            MultiFABRIKEditorUtility.ProblemsFor(Chain, _problems, _own);
            bool otherProblems = _own.Count == 0 && !_valid && _solver != null;
            var key = new StringBuilder();
            foreach (string problem in _own)
            {
                key.Append(problem).Append('\n');
            }
            key.Append(otherProblems);
            string messagesKey = key.ToString();
            if (messagesKey == _messagesKey)
            {
                return;
            }
            _messagesKey = messagesKey;

            _messages.Clear();
            foreach (string problem in _own)
            {
                _messages.Add(new HelpBox(problem, HelpBoxMessageType.Error));
            }
            if (otherProblems)
            {
                _messages.Add(new HelpBox("The solver has setup problems in other chains. Select it to see them.", HelpBoxMessageType.Info));
            }
        }

        private string Place()
        {
            if (!_valid || _index < 0)
            {
                return "Place in the tree unknown until the setup problems are fixed.";
            }
            int branch = _tree.Chains[_index].BranchIndex;
            if (branch == 0)
            {
                return "Root chain";
            }
            MultiFABRIKChain owner = _chains[_tree.Owners[branch]];
            string ownerName = owner.ChainName;
            if (string.IsNullOrEmpty(ownerName))
            {
                ownerName = owner.name;
            }
            return $"Branches from {ownerName}";
        }

        private void AddToParentSolver()
        {
            if (_parentSolver == null)
            {
                return;
            }
            MultiFABRIKEditorUtility.AddToSolver(_parentSolver, new[] { Chain });
            Refresh();
        }

        // The tree reads the mode when it is built, so it cannot change on a running solver.
        private void OnJunctionChanged(ChangeEvent<System.Enum> change)
        {
            var mode = (MultiFABRIKJunctionMode)change.newValue;
            serializedObject.ApplyModifiedProperties();
            MultiFABRIKEditorUtility.SetJunction(Chain.transform, mode);
            serializedObject.Update();
            Refresh();
        }
    }
}
