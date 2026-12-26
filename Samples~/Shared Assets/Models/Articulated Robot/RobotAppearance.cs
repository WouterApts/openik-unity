using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Showcase
{
    /// <summary>Controls the engraved chest logo and glowing eye on the sample robot.</summary>
    [ExecuteAlways]
    [DisallowMultipleComponent]
    public sealed class RobotAppearance : MonoBehaviour
    {
        [SerializeField, Tooltip("Swaps the blank chestplate for the engraved OpenIK logo.")]
        private bool showChestLogo;

        [SerializeField, Tooltip("Colors the recessed floor black. The edges and sidewalls keep the chestplate finish.")]
        private bool blackChestEngraving = true;

        [SerializeField, Tooltip("Shows the white, glowing OpenIK O on the visor.")]
        private bool showEyeLogo;

        [SerializeField, HideInInspector] private Renderer robotRenderer;
        [SerializeField, HideInInspector] private SkinnedMeshRenderer chestRenderer;
        [SerializeField, HideInInspector] private Mesh plainChestMesh;
        [SerializeField, HideInInspector] private Mesh engravedChestMesh;
        [SerializeField, HideInInspector] private Material plainChest;
        [SerializeField, HideInInspector] private Material engravingMaterial;
        [SerializeField, HideInInspector] private Material plainVisor;
        [SerializeField, HideInInspector] private Material eyeLogoMaterial;

        private readonly List<Material> materials = new List<Material>(8);

        /// <summary>Shows or hides the chest wordmark on this robot.</summary>
        public bool ShowChestLogo
        {
            get => showChestLogo;
            set
            {
                showChestLogo = value;
                if (isActiveAndEnabled) ApplyAppearance(showChestLogo, showEyeLogo);
            }
        }

        /// <summary>Uses black on the engraving floor instead of the chestplate finish.</summary>
        public bool BlackChestEngraving
        {
            get => blackChestEngraving;
            set
            {
                blackChestEngraving = value;
                if (isActiveAndEnabled) ApplyAppearance(showChestLogo, showEyeLogo);
            }
        }

        /// <summary>Shows or hides the glowing OpenIK O on this robot's visor.</summary>
        public bool ShowEyeLogo
        {
            get => showEyeLogo;
            set
            {
                showEyeLogo = value;
                if (isActiveAndEnabled) ApplyAppearance(showChestLogo, showEyeLogo);
            }
        }

        private void OnEnable() => ApplyAppearance(showChestLogo, showEyeLogo);

#if UNITY_EDITOR
        private void OnValidate()
        {
            // OnValidate may run while assets load. Change the renderer on the next editor tick.
            UnityEditor.EditorApplication.delayCall -= RefreshInEditor;
            UnityEditor.EditorApplication.delayCall += RefreshInEditor;
        }

        private void RefreshInEditor()
        {
            if (this && isActiveAndEnabled) ApplyAppearance(showChestLogo, showEyeLogo);
        }
#endif

        private void OnDisable()
        {
#if UNITY_EDITOR
            UnityEditor.EditorApplication.delayCall -= RefreshInEditor;
#endif
            ApplyAppearance(false, false);
        }

        private void ApplyAppearance(bool chest, bool eye)
        {
            if (chestRenderer && plainChestMesh && engravedChestMesh && plainChest && engravingMaterial)
            {
                Mesh mesh = chest ? engravedChestMesh : plainChestMesh;
                if (chestRenderer.sharedMesh != mesh) chestRenderer.sharedMesh = mesh;

                chestRenderer.GetSharedMaterials(materials);
                Material interior = blackChestEngraving ? engravingMaterial : plainChest;
                int count = chest ? 2 : 1;
                if (materials.Count != count || materials[0] != plainChest || (chest && materials[1] != interior))
                {
                    materials.Clear();
                    materials.Add(plainChest);
                    if (chest) materials.Add(interior);
                    chestRenderer.SetSharedMaterials(materials);
                }
            }

            if (!robotRenderer) return;

            robotRenderer.GetSharedMaterials(materials);
            bool changed = false;
            for (int i = 0; i < materials.Count; i++)
            {
                Material current = materials[i];
                Material replacement = current;
                if (plainVisor && eyeLogoMaterial && (current == plainVisor || current == eyeLogoMaterial))
                    replacement = eye ? eyeLogoMaterial : plainVisor;

                if (current == replacement) continue;
                materials[i] = replacement;
                changed = true;
            }

            if (changed) robotRenderer.SetSharedMaterials(materials);
        }
    }
}
