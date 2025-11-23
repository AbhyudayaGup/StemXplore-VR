using UnityEngine;

public class LookAtPlayer : MonoBehaviour
{
    private Transform player;

    private void Awake()
    {
        player = GameObject.FindGameObjectWithTag("Player").transform;
    }

    private void Update()
    {
        if (player == null) return;

        // Direction to player, ignoring Y-axis
        Vector3 direction = player.position - transform.position;
        direction.y = 0f;

        if (direction.sqrMagnitude > 0.001f)
        {
            Quaternion targetRotation = Quaternion.LookRotation(direction);
            float yRotation = targetRotation.eulerAngles.y + 180f; // add 180°
            transform.rotation = Quaternion.Euler(0f, yRotation, 0f);
        }
    }
}
