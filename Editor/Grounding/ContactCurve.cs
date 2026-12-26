using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Editor
{
    // Turns the contacts of one foot into the curve that Leg Grounder reads: 1 while the foot is planted and
    // 0 while it swings. Every contact gets four keys, so the curve stays easy to edit by hand.
    internal static class ContactCurve
    {
        // Seconds in which the curve rises before a landing, and falls around the moment the foot leaves.
        private const float RiseTime = 0.15f;
        private const float FallTime = 0.1f;

        // Leg Grounder takes away the last height of a landing foot while the curve rises from 0.9 to 1.
        // The curve reaches 0.9 as the foot touches the floor, and spends this part of the rise after that.
        private const float RiseAfterTouch = 0.1955f;

        // Keys closer together than this, in seconds, become one.
        private const float SameTime = 1e-3f;

        internal static AnimationCurve Create(List<FootContact> contacts, float length, bool loops)
        {
            List<FootContact> all = contacts;
            if (loops)
            {
                all = new List<FootContact>();
                for (int cycle = -1; cycle <= 1; cycle++)
                {
                    foreach (FootContact contact in contacts)
                    {
                        all.Add(new FootContact(contact.Start + cycle * length, contact.End + cycle * length));
                    }
                }
                all.Sort((a, b) => a.Start.CompareTo(b.Start));
            }
            return new AnimationCurve(Cut(CreateKeys(all), length));
        }

        // The part of the clip, from 0 to 1, in which the foot is planted.
        internal static float PlantedShare(AnimationCurve curve)
        {
            const int samples = 200;
            float length = curve[curve.length - 1].time;
            int planted = 0;
            for (int i = 0; i < samples; i++)
            {
                if (curve.Evaluate(length * (i + 0.5f) / samples) >= 0.5f)
                {
                    planted++;
                }
            }
            return (float)planted / samples;
        }

        // All keys have flat tangents, which gives a smooth step between two keys.
        private static List<Vector2> CreateKeys(List<FootContact> contacts)
        {
            var keys = new List<Vector2>();
            float previousFall = 0f;
            foreach (FootContact contact in contacts)
            {
                float planted = contact.Start + RiseAfterTouch * RiseTime;
                float fall = contact.End - FallTime * 0.5f;
                if (planted > fall)
                {
                    // A very short contact still counts as planted for a moment.
                    planted = (planted + fall) * 0.5f;
                    fall = planted;
                }

                float swing = planted - previousFall;
                if (keys.Count == 0)
                {
                    keys.Add(new Vector2(planted - RiseTime, 0f));
                }
                else if (swing <= SameTime)
                {
                    // The foot never leaves the floor in between. Continue the contact before this one.
                    keys.RemoveAt(keys.Count - 1);
                    previousFall = Mathf.Max(previousFall, fall);
                    keys.Add(new Vector2(previousFall, 1f));
                    continue;
                }
                else if (swing < FallTime + RiseTime)
                {
                    // There is no time to reach zero, so the curve only dips.
                    float depth = swing / (FallTime + RiseTime);
                    keys.Add(new Vector2(previousFall + depth * FallTime, 1f - depth));
                }
                else
                {
                    keys.Add(new Vector2(previousFall + FallTime, 0f));
                    keys.Add(new Vector2(planted - RiseTime, 0f));
                }
                keys.Add(new Vector2(planted, 1f));
                keys.Add(new Vector2(fall, 1f));
                previousFall = fall;
            }
            if (keys.Count > 0)
            {
                keys.Add(new Vector2(previousFall + FallTime, 0f));
            }
            return keys;
        }

        // Keeps the keys inside the clip and adds one at each end. The end keys take the value and slope of
        // the curve there, so cutting does not change its shape.
        private static Keyframe[] Cut(List<Vector2> keys, float length)
        {
            var cut = new List<Keyframe> { KeyAt(keys, 0f) };
            foreach (Vector2 key in keys)
            {
                float previous = cut[cut.Count - 1].time;
                if (key.x > previous + SameTime && key.x < length - SameTime)
                {
                    cut.Add(new Keyframe(key.x, key.y, 0f, 0f));
                }
            }
            // A clip that holds one pose has no length.
            if (length > 0f)
            {
                cut.Add(KeyAt(keys, length));
            }
            return cut.ToArray();
        }

        private static Keyframe KeyAt(List<Vector2> keys, float time)
        {
            for (int i = 1; i < keys.Count; i++)
            {
                Vector2 from = keys[i - 1];
                Vector2 to = keys[i];
                if (time >= from.x && time < to.x)
                {
                    float duration = to.x - from.x;
                    float t = (time - from.x) / duration;
                    float value = Mathf.SmoothStep(from.y, to.y, t);
                    float slope = (to.y - from.y) * 6f * t * (1f - t) / duration;
                    return new Keyframe(time, value, slope, slope);
                }
            }
            return new Keyframe(time, 0f, 0f, 0f);
        }
    }
}
