using System;
using UnityEngine;

namespace OpenIK
{
    // Gives Timeline Preview a place in LateUpdate, where the solvers run in Play mode: after Timeline
    // writes the frame, and before the Cinemachine brain and later LateUpdate scripts read it. Unity cannot
    // attach a script from an Editor assembly, so this one lives here. It does nothing in builds.
    [ExecuteAlways]
    [AddComponentMenu("")]
    internal sealed class IKPreviewRunner : MonoBehaviour
    {
#if UNITY_EDITOR
        internal static event Action LateUpdated;

        private void LateUpdate()
        {
            LateUpdated?.Invoke();
        }
#endif
    }
}
