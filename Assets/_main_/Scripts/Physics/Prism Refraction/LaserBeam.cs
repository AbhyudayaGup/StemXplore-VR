using UnityEngine;

public class LaserBeam : MonoBehaviour
{
    [Header("=== Hiearchy References")]
    [SerializeField] Transform beamVisual;

    [Header("=== Settings")]
    [SerializeField] float maxDistance = 100f;

    Vector3 origin, direction;

    private void Start()
    {
        UpdateBeam();
    }

    private void Update()
    {
        UpdateBeam();
    }

    private void OnValidate()
    {
        UpdateBeam();
    }

    private void UpdateBeam()
    {
        if (origin != transform.position)
        {
            origin = transform.position;
            direction = transform.forward;

            float hitDistance = maxDistance;

            if (Physics.Raycast(origin, direction, out RaycastHit hit, maxDistance))
            {
                hitDistance = hit.distance;

                beamVisual.localPosition = new Vector3(0, 0, hitDistance / (transform.localScale.z * 2f));
                Vector3 beamScale = beamVisual.localScale;
                beamScale.y = hitDistance / (2f * transform.localScale.z) + 0.05f;
                beamVisual.localScale = beamScale;
            }
        }
    }
}
