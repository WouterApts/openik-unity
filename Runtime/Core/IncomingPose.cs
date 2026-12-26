using System.Collections.Generic;
using UnityEngine;

namespace OpenIK
{
    // Remembers the local pose that joints had before IK moved them. An Animator does not write every joint
    // in every frame, so IK needs this to tell a new pose from its own last result.
    internal sealed class IncomingPose
    {
        // Unity can change the last bits of a rotation when the same value is written again.
        private const float RotationTolerance = 1e-6f;

        private readonly List<Joint> _joints = new();

        public void Clear()
        {
            _joints.Clear();
        }

        // Starts from the joint's current pose.
        public void Add(Transform transform)
        {
            var joint = new Joint { Transform = transform };
            transform.GetLocalPositionAndRotation(out joint.Position, out joint.Rotation);
            joint.LastPosition = joint.Position;
            joint.LastRotation = joint.Rotation;
            _joints.Add(joint);
        }

        // The local turn from a joint's last rotation back to its incoming one.
        public Quaternion GetUndo(int index)
        {
            Joint joint = _joints[index];
            return Quaternion.Inverse(joint.LastRotation) * joint.Rotation;
        }

        // Takes over what something else wrote since the last result.
        public void Read()
        {
            foreach (Joint joint in _joints)
            {
                Read(joint);
            }
        }

        // Puts the joints back in the incoming pose, except where something else moved them since.
        public void Restore()
        {
            foreach (Joint joint in _joints)
            {
                if (joint.Transform == null)
                {
                    continue;
                }
                Read(joint);
                bool holdsResult = !joint.Position.Equals(joint.LastPosition) || !IsSameRotation(joint.Rotation, joint.LastRotation);
                if (holdsResult)
                {
                    joint.Transform.SetLocalPositionAndRotation(joint.Position, joint.Rotation);
                    RecordResult(joint);
                }
            }
        }

        // Call this after IK wrote the joints.
        public void RecordResult()
        {
            foreach (Joint joint in _joints)
            {
                RecordResult(joint);
            }
        }

        private static void Read(Joint joint)
        {
            joint.Transform.GetLocalPositionAndRotation(out Vector3 position, out Quaternion rotation);
            if (!position.Equals(joint.LastPosition))
            {
                joint.Position = position;
                joint.LastPosition = position;
            }
            if (!IsSameRotation(rotation, joint.LastRotation))
            {
                joint.Rotation = rotation;
                joint.LastRotation = rotation;
            }
        }

        private static void RecordResult(Joint joint)
        {
            if (joint.Transform != null)
            {
                joint.Transform.GetLocalPositionAndRotation(out joint.LastPosition, out joint.LastRotation);
            }
        }

        private static bool IsSameRotation(Quaternion a, Quaternion b)
        {
            // q and -q are the same rotation.
            float sign = Quaternion.Dot(a, b) < 0f ? -1f : 1f;
            return Mathf.Abs(a.x - sign * b.x) <= RotationTolerance
                && Mathf.Abs(a.y - sign * b.y) <= RotationTolerance
                && Mathf.Abs(a.z - sign * b.z) <= RotationTolerance
                && Mathf.Abs(a.w - sign * b.w) <= RotationTolerance;
        }

        private sealed class Joint
        {
            public Transform Transform;

            // The incoming pose.
            public Vector3 Position;
            public Quaternion Rotation;

            // The pose the transform had when it was last read or written here.
            public Vector3 LastPosition;
            public Quaternion LastRotation;
        }
    }
}
