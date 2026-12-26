using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;
using UnityEngine.Playables;

namespace OpenIK.Editor.Timeline
{
    // Runs the timeline forward from its start, as Play mode would, and keeps the joints' pose per frame.
    // Solvers can depend on the path they took, so a frame's pose only exists at the end of this pass.
    internal sealed class TimelinePreviewSimulation
    {
        private readonly PlayableDirector _director;
        private readonly TimelinePreviewRig _rig;
        private readonly double _frameRate;
        private readonly float _deltaTime;
        private readonly int _jointCount;
        private readonly Vector3[] _positions;
        private readonly Quaternion[] _rotations;

        internal int FrameCount { get; }
        internal int SimulatedFrames { get; private set; }
        internal bool IsComplete => SimulatedFrames >= FrameCount;

        internal TimelinePreviewSimulation(PlayableDirector director, TimelinePreviewRig rig, double frameRate)
        {
            _director = director;
            _rig = rig;
            _frameRate = frameRate > 0.0 ? frameRate : 60.0;
            _deltaTime = (float)(1.0 / _frameRate);
            _jointCount = rig.Joints.Count;
            FrameCount = Mathf.CeilToInt((float)(director.duration * _frameRate)) + 1;
            _positions = new Vector3[FrameCount * _jointCount];
            _rotations = new Quaternion[FrameCount * _jointCount];
            rig.RestartSolvers();
        }

        // Simulates frames until the budget runs out, then puts the scene back at the playhead. Runs in
        // one call, so no render sees a simulated frame.
        internal void Advance(double budgetMilliseconds)
        {
            if (IsComplete || !_director.playableGraph.IsValid())
            {
                return;
            }

            double playhead = _director.time;
            if (SimulatedFrames > 0)
            {
                WriteFrame(SimulatedFrames - 1);
            }
            else
            {
                _rig.WriteStartPose();
            }

            // At least one frame per call, so a slow timeline still makes progress.
            Stopwatch watch = Stopwatch.StartNew();
            do
            {
                SimulateFrame(SimulatedFrames);
                SimulatedFrames++;
            }
            while (!IsComplete && watch.Elapsed.TotalMilliseconds < budgetMilliseconds);

            _director.time = playhead;
            _director.Evaluate();
            Show(playhead);
        }

        // Writes the cached pose for a time, or the latest simulated pose when it is not reached yet.
        internal void Show(double time)
        {
            if (SimulatedFrames == 0)
            {
                return;
            }

            int frame = Mathf.RoundToInt((float)(time * _frameRate));
            frame = Mathf.Clamp(frame, 0, SimulatedFrames - 1);
            WriteFrame(frame);
        }

        private void SimulateFrame(int frame)
        {
            IReadOnlyList<OpenIKSolverBase> solvers = _rig.Solvers;
            foreach (OpenIKSolverBase solver in solvers)
            {
                if (solver != null && solver.ResetBeforeAnimation)
                {
                    solver.ResetToInitialPose();
                }
            }

            _director.time = frame / _frameRate;
            _director.Evaluate();

            foreach (OpenIKSolverBase solver in solvers)
            {
                if (solver != null && solver.isActiveAndEnabled)
                {
                    solver.Step(_deltaTime);
                }
            }

            ReadFrame(frame);
        }

        private void ReadFrame(int frame)
        {
            int start = frame * _jointCount;
            IReadOnlyList<Transform> joints = _rig.Joints;
            for (int i = 0; i < _jointCount; i++)
            {
                Transform joint = joints[i];
                if (joint != null)
                {
                    joint.GetLocalPositionAndRotation(out _positions[start + i], out _rotations[start + i]);
                }
            }
        }

        private void WriteFrame(int frame)
        {
            int start = frame * _jointCount;
            IReadOnlyList<Transform> joints = _rig.Joints;
            for (int i = 0; i < _jointCount; i++)
            {
                Transform joint = joints[i];
                if (joint != null)
                {
                    joint.SetLocalPositionAndRotation(_positions[start + i], _rotations[start + i]);
                }
            }
        }
    }
}
