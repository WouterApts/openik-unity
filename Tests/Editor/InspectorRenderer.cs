using System;
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.UIElements;
using UnityEngine;
using UnityEngine.UIElements;
using Object = UnityEngine.Object;

namespace OpenIK.Editor.Tests
{
    // Shows an object's Inspector in a window for half a second, so its UI Toolkit elements build, bind,
    // and run their timed refreshes. An exception in any of them logs an error, which fails the test.
    // The optional use action runs after that, with the Inspector still open for another half second.
    internal static class InspectorRenderer
    {
        private const double ShowSeconds = 0.5;

        internal static IEnumerator Render(Object target, Action<VisualElement> use = null)
        {
            return Render(new[] { target }, use);
        }

        internal static IEnumerator Render(Object[] targets, Action<VisualElement> use = null)
        {
            UnityEditor.Editor inspector = UnityEditor.Editor.CreateEditor(targets);
            Host host = ScriptableObject.CreateInstance<Host>();
            try
            {
                host.position = new Rect(100f, 100f, 450f, 800f);
                host.ShowUtility();
                var element = new InspectorElement(inspector);
                host.rootVisualElement.Add(element);
                yield return Show(host);
                Assert.That(element.childCount, Is.GreaterThan(0));
                if (use != null)
                {
                    use(element);
                    yield return Show(host);
                }
            }
            finally
            {
                host.Close();
                Object.DestroyImmediate(inspector);
            }
        }

        // Presses a button as the keyboard does.
        internal static void Press(Button button)
        {
            using NavigationSubmitEvent submit = NavigationSubmitEvent.GetPooled();
            submit.target = button;
            button.SendEvent(submit);
        }

        // The texts of the notes and warnings that the Inspector shows, from top to bottom.
        internal static List<string> VisibleNotes(VisualElement inspector)
        {
            var notes = new List<string>();
            foreach (HelpBox note in inspector.Query<HelpBox>().ToList())
            {
                bool isVisible = true;
                for (VisualElement element = note; element != null; element = element.parent)
                {
                    if (element.resolvedStyle.display == DisplayStyle.None)
                    {
                        isVisible = false;
                    }
                }
                if (isVisible)
                {
                    notes.Add(note.text);
                }
            }
            return notes;
        }

        internal static IEnumerator Show(EditorWindow host)
        {
            double end = EditorApplication.timeSinceStartup + ShowSeconds;
            while (EditorApplication.timeSinceStartup < end)
            {
                host.Repaint();
                yield return null;
            }
        }

        private sealed class Host : EditorWindow
        {
        }
    }
}
