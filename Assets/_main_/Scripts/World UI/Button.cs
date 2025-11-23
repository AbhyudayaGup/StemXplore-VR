using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Events;

public class Button : MonoBehaviour
{
    [Header("References")]
    [SerializeField] Renderer rend;
    
    [Header("Style")]
    [SerializeField] Color onEnter, onClick;

    [Header("Events")]
    [SerializeField] UnityEvent OnPlayerEnter, OnPlayerExit, OnPlayerClick;

    private Color originalColor;
    private bool isGazing = false;
    private Material mat;

    private void Start()
    {
        rend = rend == null ? GetComponent<Renderer>(): rend;
        if(rend != null)
            mat = rend?.material;

        if (mat != null)
            originalColor = mat.color;
    }

    private void Update()
    {
        if (isGazing && Input.GetKeyDown(KeyCode.JoystickButton0))
        {
            if (mat != null)
                mat.color = onClick;
            OnPlayerClick.Invoke();
        }
    }

    public void OnPointerEnter()
    {
        isGazing = true;
        if (mat != null)
            mat.color = onEnter;
        OnPlayerEnter.Invoke();
    }

    public void OnPointerExit()
    {
        isGazing = false;
        if (mat != null)
            mat.color = originalColor;
        OnPlayerExit.Invoke();
    }

    public void OnPointerClick()
    {
        if(mat != null)
            mat.color = onClick;
        OnPlayerClick.Invoke();
    }
}
