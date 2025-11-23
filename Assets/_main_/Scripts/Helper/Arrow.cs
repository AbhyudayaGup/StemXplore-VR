using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using DG.Tweening;

public class Arrow : MonoBehaviour
{
    [Range(0, 1)]
    public float moveAmount = 0.5f;      // How much to move up/down
    [Range(0, 2)]
    public float moveDuration = 0.5f;    // Duration of one up/down move

    private void Start()
    {
        // Save initial position
        Vector3 startPos = transform.position;

        // Target position (upward)
        Vector3 endPos = startPos + Vector3.down * moveAmount;

        // Animate between positions
        transform.DOMove(endPos, moveDuration)
                 .SetLoops(-1, LoopType.Yoyo)
                 .SetEase(Ease.InOutSine);
    }
}
