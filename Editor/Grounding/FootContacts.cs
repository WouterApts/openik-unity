using System;
using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Editor
{
    // A part of a clip, in seconds, in which a foot stands on the floor. Start lies before the clip when the
    // foot already stands there at the first frame, and End lies after it when it still does at the last one.
    // In a looping clip, End can lie past the loop point.
    internal readonly struct FootContact
    {
        internal readonly float Start;
        internal readonly float End;

        internal FootContact(float start, float end)
        {
            Start = start;
            End = end;
        }
    }

    // Finds when each foot of a sampled clip stands on the floor. A sole rolls from heel to toe, so a foot
    // stands as long as one point of its sole is near the floor and at rest on it. Speeds are in leg
    // lengths per second and distances in leg lengths.
    internal sealed class FootContacts
    {
        // A sole point at rest moves slower than this, or than half the walking speed when that is faster. The
        // room is needed because a retargeted clip does not hold a standing foot perfectly still.
        private const float RestSpeed = 0.5f;
        private const float WalkingFraction = 0.5f;

        // A foot that comes down faster than this has not landed yet.
        private const float LandingSpeed = 0.35f;

        // How far above its resting height a sole point counts as near the floor. The resting height itself
        // can lie at most FloorHeight above the Root plane, so a foot that hangs still in the air does not count.
        private const float NearFloor = 0.06f;
        private const float FloorHeight = 0.06f;

        // A foot that stays near the floor and moves less than this over it only slips, and does not step.
        private const float ShortestStep = 0.1f;

        // Shorter contacts, in seconds, are noise.
        private const float ShortestContact = 0.035f;

        // How far a contact runs on past the first or last frame of a clip, in seconds.
        private const float BeyondClip = 1f;

        private readonly SoleMotion _motion;
        private readonly FloorMotion _floor;

        // Below this height, a sole point of the leg is near the floor.
        private readonly float[] _nearFloor;

        internal FootContacts(SoleMotion motion)
        {
            _motion = motion;
            _nearFloor = new float[motion.LegCount];
            for (int leg = 0; leg < _nearFloor.Length; leg++)
            {
                _nearFloor[leg] = Mathf.Min(FindRestingHeight(leg), FloorHeight) + NearFloor;
            }
            _floor = FloorMotion.Find(motion, _nearFloor);
        }

        internal List<FootContact> Find(int leg)
        {
            var stands = new bool[_motion.SampleCount];
            for (int i = 0; i < stands.Length; i++)
            {
                stands[i] = Stands(i, leg);
            }
            JoinSlips(stands, leg);
            return ToContacts(stands, leg);
        }

        private bool Stands(int sample, int leg)
        {
            Vector3 walking = _motion.CharacterVelocity(sample) - _floor.VelocityAt(_motion.CharacterPosition(sample));
            walking.y = 0f;
            float restSpeed = Mathf.Max(RestSpeed, WalkingFraction * walking.magnitude);
            for (int point = 0; point < _motion.PointCount; point++)
            {
                bool isNearFloor = _motion.Position(sample, leg, point).y < _nearFloor[leg];
                if (isNearFloor && VelocityOverFloor(sample, leg, point).magnitude < restSpeed)
                {
                    return true;
                }
            }
            return false;
        }

        private Vector3 VelocityOverFloor(int sample, int leg, int point)
        {
            Vector3 position = _motion.Position(sample, leg, point);
            return _motion.Velocity(sample, leg, point) - _floor.VelocityAt(position);
        }

        private int FindLowestPoint(int sample, int leg)
        {
            int lowest = 0;
            for (int point = 1; point < _motion.PointCount; point++)
            {
                if (_motion.Position(sample, leg, point).y < _motion.Position(sample, leg, lowest).y)
                {
                    lowest = point;
                }
            }
            return lowest;
        }

        // The lower quarter of the sole's heights over the clip. The very lowest height is often a short dip
        // as the heel lands.
        private float FindRestingHeight(int leg)
        {
            var heights = new float[_motion.SampleCount];
            for (int i = 0; i < heights.Length; i++)
            {
                heights[i] = _motion.Position(i, leg, FindLowestPoint(i, leg)).y;
            }
            Array.Sort(heights);
            return heights[heights.Length / 4];
        }

        // Joins two contacts when the foot does not step between them.
        private void JoinSlips(bool[] stands, int leg)
        {
            int first = Array.IndexOf(stands, true);
            if (first < 0)
            {
                return;
            }
            // Go around a looping clip from one contact, so that every gap ends at the next one.
            int last = _motion.Loops ? first + stands.Length : Array.LastIndexOf(stands, true);
            int gap = first;
            for (int k = first; k <= last; k++)
            {
                if (stands[k % stands.Length])
                {
                    if (!Steps(leg, gap, k))
                    {
                        for (int i = gap; i < k; i++)
                        {
                            stands[i % stands.Length] = true;
                        }
                    }
                    gap = k + 1;
                }
            }
        }

        private bool Steps(int leg, int from, int to)
        {
            int middle = _motion.PointCount / 2;
            Vector3 moved = Vector3.zero;
            for (int k = from; k < to; k++)
            {
                int sample = k % _motion.SampleCount;
                float height = _motion.Position(sample, leg, FindLowestPoint(sample, leg)).y;
                if (height >= _nearFloor[leg])
                {
                    return true;
                }
                moved += VelocityOverFloor(sample, leg, middle) * _motion.Interval;
            }
            moved.y = 0f;
            return moved.magnitude > ShortestStep;
        }

        private List<FootContact> ToContacts(bool[] stands, int leg)
        {
            var contacts = new List<FootContact>();
            int samples = stands.Length;
            int first = Array.IndexOf(stands, false);
            if (first < 0)
            {
                contacts.Add(new FootContact(-BeyondClip, _motion.Length + BeyondClip));
                return contacts;
            }
            // Go around a looping clip from a sample in the air, so no contact is cut in two.
            int offset = _motion.Loops ? first : 0;
            int start = -1;
            for (int k = offset; k <= offset + samples; k++)
            {
                bool isStanding = k < offset + samples && stands[k % samples];
                if (!isStanding)
                {
                    if (start >= 0)
                    {
                        AddContact(contacts, start, k);
                    }
                    start = -1;
                }
                else if (start < 0 && !IsComingDown(k % samples, leg))
                {
                    start = k;
                }
            }
            return contacts;
        }

        // A foot can already move along with the floor while it still comes down.
        private bool IsComingDown(int sample, int leg)
        {
            int lowest = FindLowestPoint(sample, leg);
            return _motion.Velocity(sample, leg, lowest).y < -LandingSpeed;
        }

        private void AddContact(List<FootContact> contacts, int startSample, int endSample)
        {
            float start = startSample * _motion.Interval;
            float end = endSample * _motion.Interval;
            if (_motion.Loops)
            {
                if (start >= _motion.Length)
                {
                    start -= _motion.Length;
                    end -= _motion.Length;
                }
            }
            else
            {
                if (startSample == 0)
                {
                    start = -BeyondClip;
                }
                if (endSample == _motion.SampleCount)
                {
                    end = _motion.Length + BeyondClip;
                }
            }
            if (end - start >= ShortestContact)
            {
                contacts.Add(new FootContact(start, end));
            }
        }
    }
}
