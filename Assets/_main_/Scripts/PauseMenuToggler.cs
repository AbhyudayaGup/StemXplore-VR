using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem.XR;

public class PauseMenuToggler : MonoBehaviour
{
    [SerializeField] CanvasGroup settingsCG;
    [SerializeField] PlayerController controller;

    private bool isPaused = false;


    void Start()
    {
        
    }

    // Update is called once per frame
    void Update()
    {
        if (Input.GetKeyDown(KeyCode.Joystick1Button14))
        {
            isPaused = !isPaused;

            if (isPaused)
            {
                controller.enabled = false;
                settingsCG.gameObject.SetActive(true);
                settingsCG.DOFade(1f, 1f);
            }
            else
            {
                controller.enabled = true;
                settingsCG.DOFade(0f, 1f).OnComplete(() =>
                {
                    settingsCG.gameObject.SetActive(false);
                });
            }
        }
    }
}
