using System.Collections.Generic;
using UnityEditor;
using UnityEngine;

namespace OpenIK.Editor
{
    // A value stored in EditorPrefs. It is read once and cached, because gizmos read it every repaint.
    internal abstract class EditorPreference<T>
    {
        private readonly string _key;
        private T _value;
        private bool _loaded;

        protected EditorPreference(string key, T defaultValue)
        {
            _key = key;
            DefaultValue = defaultValue;
        }

        internal T DefaultValue { get; }

        internal T Value
        {
            get
            {
                if (!_loaded)
                {
                    _value = Read(_key, DefaultValue);
                    _loaded = true;
                }

                return _value;
            }
            set
            {
                bool unchanged = _loaded && EqualityComparer<T>.Default.Equals(_value, value);
                if (unchanged)
                {
                    return;
                }

                _value = value;
                _loaded = true;
                Write(_key, value);
            }
        }

        internal void ResetToDefault()
        {
            EditorPrefs.DeleteKey(_key);
            _value = DefaultValue;
            _loaded = true;
        }

        protected abstract T Read(string key, T defaultValue);

        protected abstract void Write(string key, T value);
    }

    internal sealed class BoolPreference : EditorPreference<bool>
    {
        internal BoolPreference(string key, bool defaultValue) : base(key, defaultValue)
        {
        }

        protected override bool Read(string key, bool defaultValue)
        {
            return EditorPrefs.GetBool(key, defaultValue);
        }

        protected override void Write(string key, bool value)
        {
            EditorPrefs.SetBool(key, value);
        }
    }

    internal sealed class FloatPreference : EditorPreference<float>
    {
        internal FloatPreference(string key, float defaultValue) : base(key, defaultValue)
        {
        }

        protected override float Read(string key, float defaultValue)
        {
            return EditorPrefs.GetFloat(key, defaultValue);
        }

        protected override void Write(string key, float value)
        {
            EditorPrefs.SetFloat(key, value);
        }
    }

    // Stored as an RGBA hex string, like #FF7A10FF.
    internal sealed class ColorPreference : EditorPreference<Color>
    {
        internal ColorPreference(string key, Color defaultValue) : base(key, defaultValue)
        {
        }

        protected override Color Read(string key, Color defaultValue)
        {
            string stored = EditorPrefs.GetString(key, string.Empty);
            bool parsed = ColorUtility.TryParseHtmlString(stored, out Color color);
            if (parsed)
            {
                return color;
            }

            return defaultValue;
        }

        protected override void Write(string key, Color value)
        {
            EditorPrefs.SetString(key, "#" + ColorUtility.ToHtmlStringRGBA(value));
        }
    }
}
