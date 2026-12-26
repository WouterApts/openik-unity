using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    /// <summary>
    /// The OpenIK Pose Tool window. It starts posing sessions, lists the rig's solvers, and saves and applies
    /// pose clips. Closing the window ends its session and keeps the pose.
    /// </summary>
    public sealed class RigPosingWindow : EditorWindow
    {
        private const string WindowTitle = "OpenIK Pose Tool";
        private const string PoseRigMenuPath = "GameObject/OpenIK/Pose Rig";
        // Seconds between checks for a closed window while another view is maximized.
        private const double CloseCheckInterval = 0.25;
        // How often the window shows the session's current state.
        private const long RefreshMilliseconds = 100;

        [SerializeField] private GameObject rigRoot;
        private readonly List<RigPosingTool.SolverRow> _rows = new();
        private readonly List<SolverRowElement> _rowElements = new();
        private static double _nextCloseCheck;

        private ObjectField _rigRootField;
        private HelpBox _playModeNote;
        private VisualElement _startPanel;
        private HelpBox _startProblem;
        private Button _startButton;
        private VisualElement _sessionPanel;
        private Toggle _showJoints;
        private VisualElement _solverList;
        private VisualElement _clipSections;
        private Button _saveButton;
        private ObjectField _clipField;
        private Toggle _previewToggle;
        private Button _applyButton;
        private HelpBox _noAnimatorNote;
        private HelpBox _previewNote;

        /// <summary>Opens the Pose Tool window for a rig without starting a posing session.</summary>
        /// <param name="rig">The rig root, or null to keep the current Rig Root. Ignored while a session is active.</param>
        public static void Open(GameObject rig)
        {
            RigPosingWindow window = GetWindow<RigPosingWindow>(WindowTitle);
            window.minSize = new Vector2(320, 300);
            bool posing = RigPosingTool.Rig != null;
            if (!posing && rig != null)
            {
                window.rigRoot = rig;
            }
            window.Show();
        }

        [MenuItem("Window/Animation/OpenIK Pose Tool")]
        private static void OpenFromMenu()
        {
            GameObject root = RigPosingTool.FindRigRoot(Selection.activeGameObject);
            Open(root);
        }

        [MenuItem(PoseRigMenuPath, false, 30)]
        private static void PoseSelection()
        {
            GameObject root = RigPosingTool.FindRigRoot(Selection.activeGameObject);
            OpenAndStart(root);
        }

        [MenuItem(PoseRigMenuPath, true)]
        private static bool CanPoseSelection()
        {
            if (Application.isPlaying)
            {
                return false;
            }
            GameObject root = RigPosingTool.FindRigRoot(Selection.activeGameObject);
            string problem = StartProblem(root);
            return problem == null;
        }

        [MenuItem("CONTEXT/IKReferencePose/Pose Rig")]
        private static void PoseFromReferencePose(MenuCommand command)
        {
            var reference = (IKReferencePose)command.context;
            OpenAndStart(reference.gameObject);
        }

        [MenuItem("CONTEXT/OpenIKSolverBase/Pose Rig")]
        private static void PoseFromSolver(MenuCommand command)
        {
            var solver = (OpenIKSolverBase)command.context;
            GameObject root = RigPosingTool.FindRigRoot(solver.gameObject);
            OpenAndStart(root);
        }

        // Every Pose Rig command opens the window and starts posing, unless a session for another rig is active.
        private static void OpenAndStart(GameObject rig)
        {
            Open(rig);
            GameObject posed = RigPosingTool.Rig;
            if (posed == null)
            {
                bool canStart = !Application.isPlaying && StartProblem(rig) == null;
                if (canStart)
                {
                    RigPosingTool.Start(rig);
                }
            }
            else if (posed != rig)
            {
                RigPosingWindow window = GetWindow<RigPosingWindow>(WindowTitle);
                window.ShowNotification(new GUIContent($"Finish posing {posed.name} first."));
            }
        }

        // Explains why a rig cannot be posed, or returns null when it can.
        private static string StartProblem(GameObject rig)
        {
            if (rig == null)
            {
                return "Assign a Rig Root.";
            }
            if (EditorUtility.IsPersistent(rig))
            {
                return $"{rig.name} is an asset. Assign a GameObject from a scene or from Prefab Mode.";
            }
            bool hasSolvers = rig.GetComponentInChildren<OpenIKSolverBase>(true) != null;
            if (!hasSolvers)
            {
                return $"{rig.name} has no OpenIK solvers on it or below it.";
            }
            return null;
        }

        // Maximizing a view also destroys docked windows, and restoring it brings them back. So wait
        // until no view is maximized before treating the window as closed.
        private void OnDestroy()
        {
            _nextCloseCheck = 0;
            EditorApplication.update -= EndSessionWhenClosed;
            EditorApplication.update += EndSessionWhenClosed;
        }

        private static void EndSessionWhenClosed()
        {
            double now = EditorApplication.timeSinceStartup;
            if (now < _nextCloseCheck)
            {
                return;
            }
            _nextCloseCheck = now + CloseCheckInterval;

            bool posing = RigPosingTool.Rig != null;
            bool windowOpen = HasOpenInstances<RigPosingWindow>();
            if (!posing || windowOpen)
            {
                EditorApplication.update -= EndSessionWhenClosed;
                return;
            }
            bool viewMaximized = IsAnyViewMaximized();
            if (viewMaximized)
            {
                return;
            }
            EditorApplication.update -= EndSessionWhenClosed;
            RigPosingTool.Done();
        }

        private static bool IsAnyViewMaximized()
        {
            foreach (EditorWindow window in Resources.FindObjectsOfTypeAll<EditorWindow>())
            {
                if (window.maximized)
                {
                    return true;
                }
            }
            return false;
        }

        private void CreateGUI()
        {
            VisualElement root = rootVisualElement;
            OpenIKEditorUI.AddStyleSheet(root);
            var content = new VisualElement();
            content.AddToClassList("openik-window");
            root.Add(content);

            _rigRootField = OpenIKEditorUI.Aligned(new ObjectField("Rig Root"));
            _rigRootField.objectType = typeof(GameObject);
            _rigRootField.allowSceneObjects = true;
            _rigRootField.tooltip = "The GameObject to pose. It must have OpenIK solvers on it or below it.";
            _rigRootField.value = rigRoot;
            _rigRootField.RegisterValueChangedCallback(change =>
            {
                rigRoot = change.newValue as GameObject;
                Refresh();
            });
            content.Add(_rigRootField);

            _playModeNote = new HelpBox("Posing is available in Edit mode.", HelpBoxMessageType.Info);
            content.Add(_playModeNote);

            _startPanel = CreateStartPanel();
            content.Add(_startPanel);
            _sessionPanel = CreateSessionPanel();
            content.Add(_sessionPanel);

            root.schedule.Execute(Refresh).Every(RefreshMilliseconds);
            Refresh();
        }

        private VisualElement CreateStartPanel()
        {
            var panel = new VisualElement();
            panel.Add(new HelpBox("Assign the rig's root GameObject, usually the one with the OpenIK Reference Pose component. " +
                "Then click Start Posing.\n\n" +
                "While you pose, move the targets and poles of the enabled solvers in the Scene view to change the pose.", HelpBoxMessageType.Info));
            _startProblem = new HelpBox(string.Empty, HelpBoxMessageType.Warning);
            panel.Add(_startProblem);
            _startButton = new Button(() => RigPosingTool.Start(rigRoot));
            _startButton.text = "Start Posing";
            panel.Add(_startButton);
            return panel;
        }

        private VisualElement CreateSessionPanel()
        {
            var panel = new VisualElement();
            panel.AddToClassList("openik-window-scroll");

            var scroll = new ScrollView();
            scroll.AddToClassList("openik-window-scroll");
            panel.Add(scroll);

            var solversHeader = new VisualElement();
            solversHeader.AddToClassList(OpenIKEditorUI.RowClass);
            solversHeader.AddToClassList(OpenIKEditorUI.SpaceClass);
            var solversLabel = new Label("Solvers");
            solversLabel.AddToClassList(OpenIKEditorUI.BoldClass);
            solversLabel.AddToClassList(OpenIKEditorUI.RowFieldClass);
            solversHeader.Add(solversLabel);
            // A preference, so the choice carries over to later sessions. Also in Preferences > OpenIK.
            _showJoints = new Toggle();
            _showJoints.text = "Show Joints";
            _showJoints.tooltip = "Show the joints of every enabled solver in the Scene view.";
            _showJoints.RegisterValueChangedCallback(change =>
            {
                OpenIKPreferences.PoseToolShowJoints.Value = change.newValue;
                SceneView.RepaintAll();
            });
            solversHeader.Add(_showJoints);
            scroll.Add(solversHeader);

            _solverList = new VisualElement();
            scroll.Add(_solverList);

            _clipSections = new VisualElement();
            _clipSections.AddToClassList(OpenIKEditorUI.SpaceClass);
            scroll.Add(_clipSections);

            var export = new Label("Export");
            export.AddToClassList(OpenIKEditorUI.BoldClass);
            _clipSections.Add(export);
            _saveButton = new Button(SaveClip);
            _saveButton.text = "Save Pose as Animation Clip…";
            _saveButton.tooltip = "Save the current pose as a one-frame AnimationClip.";
            _clipSections.Add(_saveButton);

            var import = new Label("Import");
            import.AddToClassList(OpenIKEditorUI.BoldClass);
            import.AddToClassList(OpenIKEditorUI.SpaceClass);
            _clipSections.Add(import);
            _clipField = OpenIKEditorUI.Aligned(new ObjectField("Clip"));
            _clipField.objectType = typeof(AnimationClip);
            _clipField.allowSceneObjects = false;
            _clipField.RegisterValueChangedCallback(change => RigPosingTool.Clip = change.newValue as AnimationClip);
            _clipSections.Add(_clipField);
            var clipRow = new VisualElement();
            clipRow.AddToClassList(OpenIKEditorUI.RowClass);
            _previewToggle = new Toggle();
            _previewToggle.text = "Preview Clip";
            _previewToggle.tooltip = "Show this clip on the rig without changing it. A Humanoid clip can differ slightly from the posed rig.";
            _previewToggle.AddToClassList(OpenIKEditorUI.RowFieldClass);
            _previewToggle.RegisterValueChangedCallback(change => RigPosingTool.PreviewClip(change.newValue));
            clipRow.Add(_previewToggle);
            _applyButton = new Button(() => RigPosingTool.ApplyClip(RigPosingTool.Clip));
            _applyButton.text = "Apply Clip to Rig";
            _applyButton.tooltip = "Put the rig in this clip's pose to keep posing from there. You can undo this.";
            clipRow.Add(_applyButton);
            _clipSections.Add(clipRow);

            _noAnimatorNote = new HelpBox("Saving and applying clips needs an Animator on or below the rig.", HelpBoxMessageType.Info);
            scroll.Add(_noAnimatorNote);
            _previewNote = new HelpBox("Previewing the clip. Turn off Preview Clip to continue posing.", HelpBoxMessageType.Info);
            scroll.Add(_previewNote);

            // Done and Cancel run after the click is handled, because ending the session changes what the window shows.
            var finishRow = new VisualElement();
            finishRow.AddToClassList("openik-finish-row");
            var cancel = new Button(() => EditorApplication.delayCall += ConfirmCancel);
            cancel.text = "Cancel";
            cancel.tooltip = "Stop posing and revert the rig and every other scene change made during this session. Saved clips stay.";
            cancel.AddToClassList("openik-finish-button");
            finishRow.Add(cancel);
            var done = new Button(() => EditorApplication.delayCall += RigPosingTool.Done);
            done.text = "Done";
            done.tooltip = "Stop posing and keep the pose. One Undo step reverts the whole session.";
            done.AddToClassList("openik-finish-button");
            finishRow.Add(done);
            panel.Add(finishRow);
            return panel;
        }

        private void Refresh()
        {
            GameObject posed = RigPosingTool.Rig;
            bool posing = posed != null;
            bool playing = Application.isPlaying;
            if (posing)
            {
                rigRoot = posed;
            }
            if (_rigRootField.value != rigRoot)
            {
                _rigRootField.SetValueWithoutNotify(rigRoot);
            }
            _rigRootField.SetEnabled(!posing && !playing);

            OpenIKEditorUI.SetVisible(_playModeNote, playing);
            OpenIKEditorUI.SetVisible(_startPanel, !playing && !posing);
            OpenIKEditorUI.SetVisible(_sessionPanel, !playing && posing);
            if (playing)
            {
                return;
            }
            if (posing)
            {
                RefreshSession();
            }
            else
            {
                RefreshStart();
            }
        }

        private void RefreshStart()
        {
            string problem = StartProblem(rigRoot);
            bool fieldEmpty = rigRoot == null;
            bool showProblem = problem != null && !fieldEmpty;
            OpenIKEditorUI.SetVisible(_startProblem, showProblem);
            if (showProblem)
            {
                _startProblem.text = problem;
            }
            _startButton.SetEnabled(problem == null);
        }

        private void RefreshSession()
        {
            _showJoints.SetValueWithoutNotify(OpenIKPreferences.PoseToolShowJoints.Value);

            RigPosingTool.GetSolverRows(_rows);
            bool solversChanged = _rows.Count != _rowElements.Count;
            for (int i = 0; i < _rows.Count && !solversChanged; i++)
            {
                solversChanged = _rows[i].Solver != _rowElements[i].Solver;
            }
            if (solversChanged)
            {
                _solverList.Clear();
                _rowElements.Clear();
                foreach (RigPosingTool.SolverRow row in _rows)
                {
                    var element = new SolverRowElement(row.Solver);
                    _rowElements.Add(element);
                    _solverList.Add(element);
                }
            }
            bool previewing = RigPosingTool.IsPreviewingClip;
            for (int i = 0; i < _rows.Count; i++)
            {
                _rowElements[i].Refresh(_rows[i], previewing);
            }

            bool canUseClips = RigPosingTool.CanUseClips;
            AnimationClip clip = RigPosingTool.Clip;
            _clipSections.SetEnabled(canUseClips);
            _saveButton.SetEnabled(!previewing);
            if (_clipField.value != clip)
            {
                _clipField.SetValueWithoutNotify(clip);
            }
            _previewToggle.SetValueWithoutNotify(previewing);
            _previewToggle.SetEnabled(clip != null);
            _applyButton.SetEnabled(clip != null);
            OpenIKEditorUI.SetVisible(_noAnimatorNote, !canUseClips);
            OpenIKEditorUI.SetVisible(_previewNote, previewing);
        }

        private static void SaveClip()
        {
            GameObject rig = RigPosingTool.Rig;
            string path = EditorUtility.SaveFilePanelInProject("Save pose clip", rig.name + " Pose", "anim",
                "The clip stores the current pose.");
            if (string.IsNullOrEmpty(path))
            {
                return;
            }
            AnimationClip clip = RigPosingTool.SaveClip(path);
            Debug.Log($"[OpenIK] Saved '{Path.GetFileName(path)}'. Turn on Preview Clip to compare it with the posed rig.", clip);
        }

        // You cannot undo Cancel, so it asks first.
        private static void ConfirmCancel()
        {
            GameObject rig = RigPosingTool.Rig;
            if (rig == null)
            {
                return;
            }
            bool revert = EditorUtility.DisplayDialog("Cancel Posing",
                $"Revert {rig.name} and every other scene change made since posing started? You cannot undo this. Saved clips stay.",
                "Revert", "Keep Posing");
            if (revert)
            {
                RigPosingTool.Cancel();
            }
        }

        // One solver in the Solvers list: its enabled toggle, its convergence label, and the Solve and Select buttons.
        private sealed class SolverRowElement : VisualElement
        {
            internal readonly OpenIKSolverBase Solver;
            private readonly Toggle _enabled;
            private readonly Label _notConverged;
            private readonly Button _solve;
            private readonly HelpBox _needsAdapter;

            internal SolverRowElement(OpenIKSolverBase solver)
            {
                Solver = solver;
                string typeName = ObjectNames.NicifyVariableName(solver.GetType().Name);

                var row = new VisualElement();
                row.AddToClassList(OpenIKEditorUI.RowClass);
                Add(row);

                _enabled = new Toggle();
                _enabled.text = $"{solver.name} ({typeName})";
                _enabled.tooltip = $"{typeName}. Solves when its targets, poles, or Inspector settings change, or when you click Solve.";
                _enabled.AddToClassList("openik-solver-toggle");
                _enabled.RegisterValueChangedCallback(change => RigPosingTool.SetSolverEnabled(Solver, change.newValue));
                row.Add(_enabled);

                _notConverged = new Label("(not converged)");
                _notConverged.tooltip = "The latest solve did not meet the solver's tolerance. Reach or joint limits can cause this.";
                _notConverged.AddToClassList(OpenIKEditorUI.NoteClass);
                _notConverged.AddToClassList(OpenIKEditorUI.MiniLabelClass);
                row.Add(_notConverged);

                _solve = new Button(() => RigPosingTool.SolveNow(Solver));
                _solve.text = "Solve";
                row.Add(_solve);

                var select = new Button(SelectSolver);
                select.text = "Select";
                row.Add(select);

                _needsAdapter = new HelpBox("This solver needs a Pose Tool adapter. Register one with RigPosingTool.RegisterAdapter.",
                    HelpBoxMessageType.Info);
                Add(_needsAdapter);
            }

            internal void Refresh(RigPosingTool.SolverRow row, bool previewingClip)
            {
                bool canEdit = row.Supported && !previewingClip;
                _enabled.SetValueWithoutNotify(row.Enabled);
                _enabled.SetEnabled(canEdit);
                OpenIKEditorUI.SetVisible(_notConverged, row.NotConverged);
                _solve.SetEnabled(canEdit && row.Enabled);
                OpenIKEditorUI.SetVisible(_needsAdapter, !row.Supported);
            }

            private void SelectSolver()
            {
                if (Solver == null)
                {
                    return;
                }
                Selection.activeGameObject = Solver.gameObject;
                EditorGUIUtility.PingObject(Solver);
            }
        }
    }
}
