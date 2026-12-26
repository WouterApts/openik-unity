using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Editor
{
    /// <summary>
    /// Tells the Pose Tool how to work with one solver: the handles you move, the transforms that trigger a
    /// solve, and the joints it records and saves. A RigPosingTool.RegisterAdapter callback fills it in.
    /// </summary>
    public sealed class RigPoseBindings
    {
        /// <summary>Targets that get a selection button in the Scene view. Moving one triggers a solve.</summary>
        public List<Transform> Targets { get; } = new();

        /// <summary>Pole targets that get a selection button in the Scene view. Moving one triggers a solve.</summary>
        public List<Transform> Poles { get; } = new();

        /// <summary>Other transforms that trigger a solve when they move, such as the first joint of each chain.</summary>
        public List<Transform> Inputs { get; } = new();

        /// <summary>
        /// The joints the solver moves. The Pose Tool records them for Undo, blends them with the incoming pose,
        /// and saves them to pose clips.
        /// </summary>
        public List<Transform> Joints { get; } = new();

        /// <summary>The solver's chains, each in root-to-end order. Show Joints draws them in the Scene view.</summary>
        public List<IReadOnlyList<Transform>> Chains { get; } = new();

        /// <summary>The end joint of each chain. Its descendants, such as fingers or a held weapon, are also saved to pose clips.</summary>
        public List<Transform> Ends { get; } = new();

        /// <summary>Whether the solver starts enabled in a posing session. The built-in Aim IK bindings set this to false.</summary>
        public bool EnabledByDefault { get; set; } = true;
    }
}
