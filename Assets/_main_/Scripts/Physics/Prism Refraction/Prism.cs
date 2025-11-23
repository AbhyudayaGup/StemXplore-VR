using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Events;

public class Prism : MonoBehaviour
{
    [SerializeField] GameObject arrow;
    [SerializeField] UnityEvent OnPlayerClick;

    private bool isGazing = false;
    public void OnPointerEnter()
    {
        isGazing = true;
    }

    public void OnPointerExit()
    {
        isGazing = false;
    }

    private void Update()
    {
        if (isGazing && (Input.GetKeyDown(KeyCode.JoystickButton0) || Input.GetKeyDown(KeyCode.JoystickButton14)))
        {
            OnPlayerClick.Invoke();
            arrow.SetActive(false);
        }
    }

    public void OnPointerClick()
    {
        OnPlayerClick.Invoke();
        arrow.SetActive(false);
    }
}
