using UnityEngine;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // The hips correction planned for one Step, passed between the stages of PlaceHips. Heights follow
        // Root's up axis. Terrain heights are relative to the Root plane, except PlaneHeight, which is a
        // world height. Targets are offsets from the incoming hips position, before Weight.
        private struct HipsPlan
        {
            public float DeltaTime;
            public Vector3 Up;

            // Root's movement since the last step, along the Root plane and along up.
            public Vector3 Travel;
            public float Rise;

            public float PlaneHeight;

            // True when at least one leg is solved.
            public bool HasLegs;

            public float LowestFoot;

            // How far the ground plane rises over Slope Look Ahead along the direction of travel. Negative downhill.
            public float SlopeAhead;

            // From 0 on level ground and stairs, where the hips follow the lowest foot, to 1 when every
            // foot is on a slope, where they follow the ground under Root.
            public float Slope;

            public float LevelTarget;
            public float SlopeTarget;
            public float Target;

            // Minimum share of a ledge rise that the hips cancel at once.
            public float StepHold;

            // Multiplier for Hips Smooth Time while the hips come down.
            public float DropSmoothing;

            // Sum of the counted legs' ground normals. Only its direction is used.
            public Vector3 NormalSum;

            public float MaxDrop;
            public float MaxRise;

            // Blend a level and a slope target by Slope, within Max Hips Drop and Max Step Height.
            public float Combine(float level, float slope)
            {
                return Mathf.Clamp(Mathf.Lerp(level, slope, Slope), -MaxDrop, MaxRise);
            }
        }
    }
}
