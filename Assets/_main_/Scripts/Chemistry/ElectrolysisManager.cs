using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using TMPro;
using UnityEngine;
using UnityEngine.UI;

public class ElectrolysisManager : MonoBehaviour
{
    [SerializeField] TMP_Text switchTxt;
    [SerializeField] GameObject bubblePrefab, rodColor;
    [SerializeField] List<Transform> bubbleSpawnLocations;
    [SerializeField] Transform bubbleEndLocation, bubbleParent;
    [SerializeField] Image toggleBtnImage;
    [SerializeField] TMP_Text ammeterTxt;
    [SerializeField] Transform rodTr;

    private bool switchON = false;

    public void ToggleExpermentSwitch()
    {
        switchON = !switchON;
        if (switchON)
        {
            toggleBtnImage.color = Color.green;
            switchTxt.text = "Click Here to toggle switch: OFF";
            rodColor.SetActive(true);
            SmoothlyUpdateText(ammeterTxt, 1.5f, "A");
            StartCoroutine(SpawnBubble());
            StartCoroutine(IncreaseCopperRadius());
        }
        else
        {
            toggleBtnImage.color = Color.red;
            switchTxt.text = "Click Here to toggle switch: ON";
            SmoothlyUpdateText(ammeterTxt, 0.0f, "A");
            StopCoroutine(SpawnBubble());
            StopCoroutine(IncreaseCopperRadius());
        }
    }

    public IEnumerator IncreaseCopperRadius()
    {
        while(rodTr.localScale.x < 40)
        {
            yield return new WaitForSeconds(Time.deltaTime);
            Vector3 newScale = rodTr.localScale;
            newScale.x += Time.deltaTime / 3f;
            newScale.z += Time.deltaTime / 3f;

            rodTr.localScale = newScale;
        }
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

    private IEnumerator SpawnBubble()
    {
        while(switchON)
        {
            for(int i=1; i<=Random.Range(0, 4); i++)
            {
                GameObject bubble = Instantiate(bubblePrefab, bubbleSpawnLocations[Random.Range(0, bubbleSpawnLocations.Count)].position, Quaternion.identity, bubbleParent);
                bubble.transform.DOMoveY(bubbleEndLocation.position.y, Random.Range(0.5f, 1f)).SetEase(Ease.Linear).OnComplete(() => Destroy(bubble));
            }

            yield return new WaitForSeconds(0.1f); 
        }
    }
}
