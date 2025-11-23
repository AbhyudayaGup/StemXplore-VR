using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class TitrationManager : MonoBehaviour
{
    [Header("Flask Data")]
    [SerializeField] GameObject flaskObj;
    [SerializeField] Transform flaskInitialTr;
    [SerializeField] Transform target;

    [Header("Drops Data")]
    [SerializeField] GameObject dropPrefab;
    [SerializeField] Transform dropStartPosition;
    [SerializeField] Transform burettleLevel;
    [SerializeField] Transform buretteToBeakerStartTr;

    [Header("Instructions")]
    [SerializeField] GameObject pickUpInstructions;
    [SerializeField] GameObject tiltInstructions;
    [SerializeField] GameObject placeFlaskBackInstructions;
    [SerializeField] GameObject putDropletsInBeakerInstructions;
    [SerializeField] GameObject waitInstructions;
    [SerializeField] GameObject titrationCompleteInstructions;

    [Header("Beaker")]
    [SerializeField] Material beakerLiquidMat;



    private void Start()
    {

    }

    public void PickUpFlask()
    {
        pickUpInstructions.SetActive(false);

        flaskObj.transform.DOMove(target.position, 1f).OnComplete(() =>
        {
           tiltInstructions.SetActive(true);
        });
    }

    public void TiltTheFlask()
    {
        tiltInstructions.SetActive(false);
        flaskObj.transform.DORotateQuaternion(target.rotation, 1f).OnComplete(() =>
        {
            PutDropletsInBurette();
        });

    }

    public void PutDropletsInBurette()
    {
        StartCoroutine(PutDropletsInBuretteCoroutine());
    }

    public IEnumerator PutDropletsInBuretteCoroutine()
    {
        for (int i = 1; i <= 4; i++)
        {
            GameObject drop = Instantiate(dropPrefab, dropStartPosition.position, Quaternion.identity);

            yield return new WaitForSeconds(0.25f);

            Destroy(drop);

            burettleLevel.DOMoveY(i * (0.06f / 4), 0.25f);

            yield return new WaitForSeconds(0.5f);
        }

        placeFlaskBackInstructions.SetActive(true);
    }

    public void PlaceFlaskBack()
    {
        placeFlaskBackInstructions.SetActive(false);

        flaskObj.transform.DOMove(flaskInitialTr.position, 1f);
        flaskObj.transform.DORotate(flaskInitialTr.rotation.eulerAngles, 1f).OnComplete(() =>
        {
            putDropletsInBeakerInstructions.SetActive(true);
        });
    }

    public void PutDropletsInBeaker()
    {
        StartCoroutine(PutDropletsInBeakerCoroutine());
    }

    public IEnumerator PutDropletsInBeakerCoroutine()
    {
        putDropletsInBeakerInstructions.SetActive(false);
        waitInstructions.SetActive(true);

        for (int i = 1; i <= 4; i++)
        {
            GameObject drop =  Instantiate(dropPrefab, buretteToBeakerStartTr.position, Quaternion.identity);

            yield return new WaitForSeconds(0.25f);

            Destroy(drop);

            yield return new WaitForSeconds(1f);
        }


        TitrationCompleteTasks();
    }

    public void TitrationCompleteTasks()
    {
        beakerLiquidMat.DOColor(Color.magenta, "_EmissionColor", 5f).OnComplete(() =>
        {
            waitInstructions.SetActive(false);
            titrationCompleteInstructions.SetActive(true);
        });
    }
}
