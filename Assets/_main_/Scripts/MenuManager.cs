using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

public class MenuManager : MonoBehaviour
{
    [SerializeField] GameDataSO data;
    [SerializeField] GameObject PlayCanvas, levelTeleportTrigger;
    [SerializeField] CanvasGroup levelSelectCG;

    public void SaveScene(string sceneName)
    {
        data.levelToOpen = sceneName;
        levelSelectCG.DOFade(0f, 0.25f).OnComplete(() =>
        {
            levelSelectCG.gameObject.SetActive(false);
            PlayCanvas.SetActive(true);
            levelTeleportTrigger.SetActive(true);
        });
    }

    public void LoadScene()
    {
        SceneManager.LoadScene(data.levelToOpen);
    }

    public void ShowLevelSelect()
    {
        levelSelectCG.gameObject.SetActive(true);
        levelSelectCG.DOFade(1f, 1f);
    }

    public void HideLevelSelect()
    {
        levelSelectCG.DOFade(0f, 1f).OnComplete(() => levelSelectCG.gameObject.SetActive(false));
    }
}
