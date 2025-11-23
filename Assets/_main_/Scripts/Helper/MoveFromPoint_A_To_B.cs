using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Events;

public class MoveFromPoint_A_To_B : MonoBehaviour
{
    [Header("=== Hierarchy References")]
    public Transform target;
    public Material mat;

    [Header("=== Style")]
    public Color pointerEnter = Color.blue;
    public Color pointerClick = Color.green;

    [Header("=== Movement Settings")]
    [Range(1, 10)]
    public float duration;

    [Header("Events")]
    public UnityEvent OnAnimationComplete;

    private Color original;
    private bool isGazing = false;
    private Renderer _renderer;

    private void Awake()
    {
        _renderer = GetComponent<Renderer>();

        if(_renderer != null)
            original = _renderer.material.color;
    }

    private void Update()
    {
        if (isGazing && (Input.GetKeyDown(KeyCode.JoystickButton0) || Input.GetKeyDown(KeyCode.JoystickButton14)))
        {
            if(_renderer != null)
                _renderer.material.color = pointerClick;
            transform.DORotate(target.rotation.eulerAngles, duration);
            transform.DOMove(target.position, duration).OnComplete(() =>
            {
                OnAnimationComplete.Invoke();
                Destroy(this);
            });
        }
    }

    public void OnPointerEnter()
    {
        isGazing = true;
        if (_renderer != null)
            _renderer.material.color = pointerEnter;
    }

    public void OnPointerExit()
    {
        isGazing = false;
        if (_renderer != null)
            _renderer.material.color = original;
    }

    public void OnPointerClick()
    {
        if (_renderer != null)
            _renderer.material.color = pointerClick;
        transform.DORotate(target.rotation.eulerAngles, duration);
        transform.DOMove(target.position, duration).OnComplete(() =>
        {
            OnAnimationComplete.Invoke();
            Destroy(this);
        });
    }
}
