using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using TMPro;
using UnityEngine;
using UnityEngine.Events;

public class SiphonManager : MonoBehaviour
{
    [SerializeField] Transform leftBeakerTr, rightBeakerTr;
    [Range(0.5f, 2.5f)] [SerializeField] float waterFillDuration = 1f;
    [SerializeField] GameObject siphonInstructions, resetInstructions;


    public void StartSiphon()
    {
        leftBeakerTr.gameObject.SetActive(true);
        rightBeakerTr.DOScaleY(0.5f, waterFillDuration);
        leftBeakerTr.DOScaleY(0.5f, waterFillDuration).OnComplete(() =>
        {
            siphonInstructions.SetActive(false);
            resetInstructions.SetActive(true);
        });
    }

    public void ResetSiphon()
    {
        leftBeakerTr.gameObject.SetActive(false);
        rightBeakerTr.DOScaleY(1f, 0f);
        leftBeakerTr.DOScaleY(0f, 0f);

        siphonInstructions.SetActive(true);
        resetInstructions.SetActive(false);
    }
}
