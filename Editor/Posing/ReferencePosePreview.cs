using System;
using System.Linq;
using UnityEditor;
using UnityEngine;
using Object = UnityEngine.Object;

namespace OpenIK.Editor
{
    // Renders a copy of a rig in its captured reference pose for the Reference Pose Inspector. The scene rig
    // never moves. Unity's PreviewRenderUtility owns the preview scene, camera, lighting, and render texture.
    internal sealed class ReferencePosePreview : IDisposable
    {
        private readonly PreviewRenderUtility _preview = new();
        private readonly Bounds _bounds;
        private Vector2 _orbit = new(15f, 160f);
        private Vector3 _pan;
        private float _zoom = 1f;
        internal GameObject Model { get; private set; }
        internal bool HasModel { get; private set; }

        // Throws InvalidOperationException when a captured transform is no longer under the rig.
        internal ReferencePosePreview(IKReferencePose pose)
        {
            try
            {
                var container = new GameObject("Reference Pose Preview") { hideFlags = HideFlags.HideAndDontSave };
                container.SetActive(false);
                _preview.AddSingleGO(container);
                // An inactive parent prevents Awake/OnEnable while the copy's scripts are removed.
                Model = Object.Instantiate(pose.gameObject, container.transform, false);
                var copy = Model.GetComponent<IKReferencePose>();
                bool reparented = copy.Transforms.Any(t => t != null && !t.IsChildOf(Model.transform));
                if (reparented)
                {
                    throw new InvalidOperationException("The captured hierarchy has changed. Update the reference pose to preview it.");
                }
                copy.Apply();
                foreach (Component component in Model.GetComponentsInChildren<Component>(true).Reverse())
                {
                    bool keep = component == null || component is Transform || component is MeshFilter ||
                        component is MeshRenderer || component is SkinnedMeshRenderer || component is LODGroup;
                    if (!keep)
                    {
                        Object.DestroyImmediate(component);
                    }
                }
                foreach (Transform t in Model.GetComponentsInChildren<Transform>(true))
                {
                    t.gameObject.hideFlags = HideFlags.HideAndDontSave;
                }
                Model.transform.SetLocalPositionAndRotation(Vector3.zero, Quaternion.identity);
                Model.SetActive(true);
                container.SetActive(true);
                foreach (LODGroup lod in Model.GetComponentsInChildren<LODGroup>(true))
                {
                    lod.ForceLOD(0);
                }

                // Recalculate skinned bounds from the captured pose, not from the animation's bounds.
                foreach (SkinnedMeshRenderer skin in Model.GetComponentsInChildren<SkinnedMeshRenderer>())
                {
                    if (skin.sharedMesh == null)
                    {
                        continue;
                    }
                    var mesh = new Mesh();
                    try
                    {
                        skin.BakeMesh(mesh);
                        mesh.RecalculateBounds();
                        skin.localBounds = mesh.bounds;
                        skin.updateWhenOffscreen = true;
                    }
                    finally
                    {
                        Object.DestroyImmediate(mesh);
                    }
                }

                foreach (Renderer renderer in Model.GetComponentsInChildren<Renderer>())
                {
                    if (!renderer.enabled)
                    {
                        continue;
                    }
                    if (HasModel)
                    {
                        _bounds.Encapsulate(renderer.bounds);
                    }
                    else
                    {
                        _bounds = renderer.bounds;
                    }
                    HasModel = true;
                }
                _preview.camera.fieldOfView = 30f;
                _preview.camera.clearFlags = CameraClearFlags.SolidColor;
                _preview.lights[0].intensity = 1f;
                _preview.lights[1].intensity = 1f;
                _preview.ambientColor = new Color(.3f, .3f, .3f);
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        // Left drag orbits, right drag pans, and the scroll wheel zooms.
        internal void Draw(Rect rect)
        {
            if (rect.width < 1 || rect.height < 1)
            {
                return;
            }
            float radius = Mathf.Max(_bounds.extents.magnitude, .01f);
            float aspect = Mathf.Min(rect.width / rect.height, 1f);
            float distance = radius / Mathf.Sin(15f * Mathf.Deg2Rad) / aspect * _zoom;
            int control = GUIUtility.GetControlID(FocusType.Passive, rect);
            Event evt = Event.current;
            EditorGUIUtility.AddCursorRect(rect, MouseCursor.Orbit);
            if (evt.type == EventType.MouseDown && (evt.button == 0 || evt.button == 1) && rect.Contains(evt.mousePosition))
            {
                GUIUtility.hotControl = control;
                evt.Use();
            }
            if (evt.type == EventType.MouseDrag && GUIUtility.hotControl == control)
            {
                if (evt.button == 1)
                {
                    float unitsPerPixel = 2f * distance * Mathf.Tan(15f * Mathf.Deg2Rad) / rect.height;
                    _pan += Quaternion.Euler(_orbit.x, _orbit.y, 0f) * new Vector3(-evt.delta.x, evt.delta.y, 0f) * unitsPerPixel;
                }
                else
                {
                    _orbit += new Vector2(evt.delta.y, evt.delta.x) * .5f;
                    _orbit.x = Mathf.Clamp(_orbit.x, -89f, 89f);
                }
                evt.Use();
                HandleUtility.Repaint();
            }
            if (evt.type == EventType.MouseUp && GUIUtility.hotControl == control)
            {
                GUIUtility.hotControl = 0;
                evt.Use();
            }
            if (evt.type == EventType.ScrollWheel && rect.Contains(evt.mousePosition))
            {
                _zoom = Mathf.Clamp(_zoom * Mathf.Exp(evt.delta.y * .05f), .3f, 3f);
                evt.Use();
                HandleUtility.Repaint();
            }
            if (evt.type != EventType.Repaint)
            {
                return;
            }
            Quaternion rotation = Quaternion.Euler(_orbit.x, _orbit.y, 0f);
            _preview.camera.transform.SetPositionAndRotation(_bounds.center + _pan - rotation * Vector3.forward * distance, rotation);
            _preview.camera.nearClipPlane = Mathf.Max(.001f, distance - radius * 1.2f);
            _preview.camera.farClipPlane = distance + radius * 2f;
            _preview.lights[0].transform.rotation = rotation * Quaternion.Euler(40, 40, 0);
            _preview.BeginPreview(rect, GUIStyle.none);
            try
            {
                _preview.Render(true);
            }
            finally
            {
                _preview.EndAndDrawPreview(rect);
            }
        }

        public void Dispose()
        {
            _preview.Cleanup();
            Model = null;
        }
    }
}
