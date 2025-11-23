using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;

public class PauseMenu : MonoBehaviour
{
    [SerializeField] CanvasGroup settingsCG;
    [SerializeField] PlayerController controller;

    private bool isPaused = false;

    void Update()
    {
        
        Vector3 camRotation = Camera.main.transform.forward;
        camRotation.y = 0;
        camRotation.Normalize();
        Vector3 newPos = controller.transform.position + camRotation * (new Vector3(4, 0.3f, 0).magnitude);
        transform.position = newPos;
    }

    public void ResumeGame()
    {
        controller.enabled = true;
        settingsCG.DOFade(0f, 1f).OnComplete(() =>
        {
            settingsCG.gameObject.SetActive(false);
        });
    }

    public void LevelSelect()
    {
        SceneManager.LoadScene("Menu");
    }

    public void Exit()
    {
#if UNITY_EDITOR 
        EditorApplication.isPlaying = false;
#else
        Application.Quit();
#endif
    }
}
