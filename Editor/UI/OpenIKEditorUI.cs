using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine.UIElements;

namespace OpenIK.Editor
{
    // Building blocks shared by the OpenIK inspectors, windows, and preferences, which use UI Toolkit.
    internal static class OpenIKEditorUI
    {
        private const string StyleSheetPath = "Packages/com.wouterapts.openik/Editor/UI/OpenIKEditor.uss";

        internal const string HiddenClass = "openik-hidden";
        internal const string SpaceClass = "openik-space";
        internal const string IndentClass = "openik-indent";
        internal const string MiniLabelClass = "openik-mini-label";
        internal const string NoteClass = "openik-note";
        internal const string RowClass = "openik-row";
        internal const string RowFieldClass = "openik-row-field";
        internal const string BoldClass = "openik-bold";
        internal const string BoldFoldoutClass = "openik-bold-foldout";

        // How often a refresh runs for state that serialized-property tracking cannot see, such as the
        // scene, other components, or Play mode.
        internal const long RefreshMilliseconds = 200;

        private static StyleSheet _styleSheet;

        internal static VisualElement CreateRoot()
        {
            var root = new VisualElement();
            AddStyleSheet(root);
            return root;
        }

        internal static void AddStyleSheet(VisualElement element)
        {
            if (_styleSheet == null)
            {
                _styleSheet = AssetDatabase.LoadAssetAtPath<StyleSheet>(StyleSheetPath);
            }
            if (_styleSheet != null)
            {
                element.styleSheets.Add(_styleSheet);
            }
        }

        // A bold heading with space above it, like a [Header] attribute.
        internal static Label Header(string text)
        {
            var label = new Label(text);
            label.AddToClassList("openik-header");
            return label;
        }

        internal static void SetVisible(VisualElement element, bool visible)
        {
            element.EnableInClassList(HiddenClass, !visible);
        }

        // Lines a manually created field up with the PropertyFields around it in an Inspector.
        internal static T Aligned<T>(T field) where T : VisualElement
        {
            field.AddToClassList(BaseField<int>.alignedFieldUssClassName);
            return field;
        }

        // A PropertyField gives its inner field the [Tooltip] text when it binds. Replace that text now,
        // and again whenever the inner field is rebuilt.
        internal static void SetTooltip(PropertyField field, string tooltip)
        {
            field.tooltip = tooltip;
            ApplyTooltip(field);
            bool registered = field.userData as string == "openik-tooltip";
            if (!registered)
            {
                field.userData = "openik-tooltip";
                field.RegisterCallback<GeometryChangedEvent>(_ => ApplyTooltip(field));
            }
        }

        private static void ApplyTooltip(PropertyField field)
        {
            VisualElement inner = field.Q(className: BaseField<int>.ussClassName);
            if (inner != null)
            {
                inner.tooltip = field.tooltip;
            }
            Label label = field.Q<Label>(className: BaseField<int>.labelUssClassName);
            if (label != null)
            {
                label.tooltip = field.tooltip;
            }
        }

        // Calls setUp with every item that the list's + button or size field adds, and with the item above
        // it, or null for the first. Without this, Unity fills the first item with zeros and copies the
        // last item into the others, so the default values in the class are never used.
        internal static void SetUpNewItems(PropertyField field, SerializedProperty list, Action<SerializedProperty, SerializedProperty> setUp)
        {
            // The lists of several objects can differ in length, so an index that is new in one can already
            // hold an item in another.
            if (list.serializedObject.isEditingMultipleObjects)
            {
                return;
            }
            // The PropertyField creates its list when it binds, and creates another one when it binds again.
            ListView view = null;
            field.RegisterCallback<GeometryChangedEvent>(_ =>
            {
                var current = field.Q<ListView>();
                if (current != null && current != view)
                {
                    current.itemsAdded += indices => SetUpItems(list, indices, setUp);
                }
                view = current;
            });
        }

        private static void SetUpItems(SerializedProperty list, IEnumerable<int> indices, Action<SerializedProperty, SerializedProperty> setUp)
        {
            list.serializedObject.Update();
            foreach (int index in indices)
            {
                SerializedProperty previous = null;
                if (index > 0)
                {
                    previous = list.GetArrayElementAtIndex(index - 1);
                }
                setUp(list.GetArrayElementAtIndex(index), previous);
            }
            list.serializedObject.ApplyModifiedProperties();
        }

        // Calls changed after the property changes. Each tracker uses its own hidden element, so several
        // trackers in one section stay independent.
        internal static void Track(VisualElement parent, SerializedProperty property, Action changed)
        {
            VisualElement tracker = CreateTracker(parent);
            tracker.TrackPropertyValue(property, _ => changed());
        }

        // Calls changed after any property of the object changes.
        internal static void Track(VisualElement parent, SerializedObject serializedObject, Action changed)
        {
            VisualElement tracker = CreateTracker(parent);
            tracker.TrackSerializedObjectValue(serializedObject, _ => changed());
        }

        private static VisualElement CreateTracker(VisualElement parent)
        {
            var tracker = new VisualElement();
            tracker.AddToClassList(HiddenClass);
            parent.Add(tracker);
            return tracker;
        }

        // Runs refresh at a fixed interval while the element is shown.
        internal static void RefreshEvery(VisualElement element, Action refresh)
        {
            element.schedule.Execute(refresh).Every(RefreshMilliseconds);
        }
    }

    // A read-only line of text whose value lines up with the values of the fields around it.
    internal sealed class InfoField : BaseField<string>
    {
        private readonly Label _text;

        internal InfoField(string label) : this(label, new Label())
        {
        }

        private InfoField(string label, Label text) : base(label, text)
        {
            _text = text;
            AddToClassList(alignedFieldUssClassName);
        }

        public override void SetValueWithoutNotify(string newValue)
        {
            base.SetValueWithoutNotify(newValue);
            _text.text = newValue;
        }

        internal void UseMiniText()
        {
            _text.AddToClassList(OpenIKEditorUI.MiniLabelClass);
        }
    }
}
