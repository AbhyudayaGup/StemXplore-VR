using DG.Tweening;
using System;
using System.Collections;
using System.Collections.Generic;
using TMPro;
using UnityEngine;
using UnityEngine.Events;

public class ElectricityManager : MonoBehaviour
{
    [SerializeField] Material wireMat, switchMat;
    [SerializeField] List<GameObject> wires;
    [SerializeField] GameObject switchObj;
    [SerializeField] GameObject wireInstruction, switchInstruction;
    [SerializeField] Light bulb;
    [Range(0.5f, 2.5f)][SerializeField] float duration = 1f;
    [SerializeField] TMP_Text ammeterTxt, voltmeterTxt, switchTxt;


    private bool isSwitchOn = false;

    public void ConnectWires()
    {
        wireMat.DOFade(1f, duration);

        foreach(var wire in wires)
        {
            wire.SetActive(true);
        }

        wireInstruction.SetActive(false);
        switchInstruction.SetActive(true);
    }

    public void ConnectSwitch()
    {
        switchMat.DOFade(1f, duration);

        switchObj.SetActive(true);
        switchInstruction.SetActive(false);
    }


    public void ToggleSwitch()
    {
        isSwitchOn = !isSwitchOn;

        if(isSwitchOn)
        {
            SwitchTurnedON();
        }
        else
        {
            SwitchTurnedOFF();
        }
    }

    public void SwitchTurnedON()
    {
        switchMat.color = Color.green;
        switchMat.SetColor("_EmissionColor", Color.green);
        bulb.enabled = true;
        SmoothlyUpdateText(ammeterTxt, 1.5f, "A");
        SmoothlyUpdateText(voltmeterTxt, 9f, "V");
        switchTxt.text = "ON";
    }

    public void SwitchTurnedOFF()
    {
        switchMat.color = Color.red;
        switchMat.SetColor("_EmissionColor", Color.red);
        bulb.enabled = false;
        SmoothlyUpdateText(ammeterTxt, 0f, "A");
        SmoothlyUpdateText(voltmeterTxt, 0f, "V");
        switchTxt.text = "OFF";
    }

    public static void SmoothlyUpdateText(TMP_Text textComponent, float targetValue, string unitString, float duration = 1f)
    {
        float startValue = 0f;
        float.TryParse(textComponent.text.TrimEnd(unitString.ToCharArray()), out startValue);

        DOTween.Kill(textComponent);

        DOTween.To(() => startValue,
                   x =>
                   {
                       startValue = x;
                       textComponent.text = startValue.ToString("F1") + unitString;
                   },
                   targetValue,
                   duration)
            .SetEase(Ease.Linear);
    }
}
