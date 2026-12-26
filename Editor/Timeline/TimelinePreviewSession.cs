using System.Collections.Generic;
using UnityEditor;
using UnityEditor.Timeline;
using UnityEngine;
using UnityEngine.Playables;
using UnityEngine.Timeline;

namespace OpenIK.Editor.Timeline
{
    // Follows Timeline's Preview button. While a director is open and preview is off it keeps the start
    // pose current, because preview overwrites animated joints on its first sample.
    [InitializeOnLoad]
    internal static class TimelinePreviewSession
    {
        private const double SliceMilliseconds = 8.0;
        private const double RestartDelaySeconds = 0.2;

        private static PlayableDirector _director;
        private static TimelinePreviewRig _rig;
        private static TimelinePreviewWatch _watch;
        private static TimelinePreviewSimulation _simulation;
        private static GameObject _runner;
        private static bool _hasChanges;
        private static double _lastChangeTime;

        // True during any Timeline preview, even with the setting off, so the panel can turn it back on.
        internal static bool IsPreviewing => TimelineEditor.masterDirector != null && AnimationMode.InAnimationMode();

        internal static bool IsPausedByPoseTool => RigPosingTool.Rig != null;

        internal static IReadOnlyList<string> Skipped => _rig != null ? _rig.Skipped : System.Array.Empty<string>();

        internal static string Status
        {
            get
            {
                if (!TimelinePreviewSettings.Enabled)
                {
                    return "Off";
                }

                if (IsPausedByPoseTool)
                {
                    return "Paused: Pose Tool is open";
                }

                if (_rig != null && _rig.Solvers.Count == 0)
                {
                    return "No solvers to preview";
                }

                if (_simulation == null)
                {
                    return "Waiting for Timeline";
                }

                if (_simulation.IsComplete)
                {
                    return "Ready";
                }

                return $"Simulating {_simulation.SimulatedFrames} / {_simulation.FrameCount}";
            }
        }

        static TimelinePreviewSession()
        {
            EditorApplication.update += Update;
            IKPreviewRunner.LateUpdated += ShowPlayhead;
            ObjectChangeEvents.changesPublished += OnChangesPublished;
            AssemblyReloadEvents.beforeAssemblyReload += Stop;
            EditorApplication.quitting += Stop;
        }

        // Drops the cache and reads the rig again. Joints it already knew keep their start pose, because
        // their transforms can hold the animated pose by now.
        internal static void Rebuild()
        {
            _hasChanges = false;
            if (_director == null || IsPausedByPoseTool)
            {
                return;
            }

            TimelinePreviewRig previous = _rig;
            StopSimulation();
            ReadRig();
            if (previous != null)
            {
                _rig.CopyStartPose(previous);
            }
        }

        // Writes the playhead's pose after Timeline wrote the animated joints.
        private static void ShowPlayhead()
        {
            if (_simulation != null && _director != null)
            {
                _simulation.Show(_director.time);
            }
        }

        private static void Update()
        {
            PlayableDirector director = FindDirector();
            if (director != _director)
            {
                Stop();
                _director = director;
            }

            if (_director == null || IsPausedByPoseTool)
            {
                StopSimulation();
                return;
            }

            if (_rig == null)
            {
                ReadRig();
            }

            if (_watch.HasTimelineChanged())
            {
                MarkChanged();
            }

            if (ShouldRestart())
            {
                Rebuild();
            }

            bool isPreviewing = AnimationMode.InAnimationMode();
            if (!isPreviewing)
            {
                StopSimulation();
                _rig.ReadStartPose();
                return;
            }

            if (!TimelinePreviewSettings.Enabled || _rig.Solvers.Count == 0)
            {
                StopSimulation();
                return;
            }

            UpdatePreview();
        }

        private static void ReadRig()
        {
            _rig = TimelinePreviewRig.FromOpenScenes();
            _watch = new TimelinePreviewWatch(_director, _rig);
        }

        private static void UpdatePreview()
        {
            _rig.RegisterJoints();
            EnsureRunner();

            if (_simulation == null)
            {
                var timeline = _director.playableAsset as TimelineAsset;
                _simulation = new TimelinePreviewSimulation(_director, _rig, timeline.editorSettings.frameRate);
            }

            bool isPlaying = _director.state == PlayState.Playing;
            if (!isPlaying)
            {
                _simulation.Advance(SliceMilliseconds);
            }
        }

        // The director Timeline has open, unless Play mode is running or the asset is not a timeline.
        private static PlayableDirector FindDirector()
        {
            if (EditorApplication.isPlayingOrWillChangePlaymode)
            {
                return null;
            }

            PlayableDirector director = TimelineEditor.masterDirector;
            if (director == null)
            {
                return null;
            }

            var timeline = director.playableAsset as TimelineAsset;
            if (timeline == null)
            {
                return null;
            }

            return director;
        }

        private static bool ShouldRestart()
        {
            if (!_hasChanges)
            {
                return false;
            }

            double quietTime = EditorApplication.timeSinceStartup - _lastChangeTime;
            return quietTime >= RestartDelaySeconds;
        }

        private static void Stop()
        {
            StopSimulation();
            _rig = null;
            _watch = null;
            _director = null;
            _hasChanges = false;
        }

        // Returns the joints to the animation-only pose while preview stays on. When preview is already
        // off, animation mode has restored them.
        private static void StopSimulation()
        {
            if (_runner != null)
            {
                Object.DestroyImmediate(_runner);
                _runner = null;
            }

            if (_simulation == null)
            {
                return;
            }

            if (AnimationMode.InAnimationMode() && _director != null)
            {
                _rig.WriteStartPose();
                _director.Evaluate();
            }

            _simulation = null;
            _rig.EndSolvers();
        }

        private static void EnsureRunner()
        {
            if (_runner != null)
            {
                return;
            }

            _runner = new GameObject("OpenIK Timeline Preview");
            _runner.hideFlags = HideFlags.HideAndDontSave;
            _runner.AddComponent<IKPreviewRunner>();
        }

        private static void OnChangesPublished(ref ObjectChangeEventStream stream)
        {
            if (_watch == null)
            {
                return;
            }

            for (int i = 0; i < stream.length; i++)
            {
                if (_watch.IsRelevant(ref stream, i))
                {
                    MarkChanged();
                    return;
                }
            }
        }

        private static void MarkChanged()
        {
            _hasChanges = true;
            _lastChangeTime = EditorApplication.timeSinceStartup;
        }
    }
}
