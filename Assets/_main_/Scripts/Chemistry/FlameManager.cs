using DG.Tweening;
using UnityEngine;
using UnityEngine.Events;
using UnityEngine.SceneManagement;
using static UnityEngine.GraphicsBuffer;

public class FlameManager : MonoBehaviour
{
    [Header("References")]
    [SerializeField] Transform cottonPickedUpLoc;
    [SerializeField] Transform lithiumTakingLoc;
    [SerializeField] Transform sodiumTakingLoc;
    [SerializeField] Transform potassiumTakingLoc;
    [SerializeField] Transform calciumTakingLoc;
    [SerializeField] Transform copperTakingLoc;
    [SerializeField] Transform burnSaltLoc;
    [SerializeField] Transform cottonStick;
    [SerializeField] Renderer cottonFire;

    [Header("Events")]
    [SerializeField] UnityEvent OnCottonPickedUp;
    [SerializeField] UnityEvent OnTakenLithium;
    [SerializeField] UnityEvent OnTakenSodium;
    [SerializeField] UnityEvent OnTakenPotassium;
    [SerializeField] UnityEvent OnTakenCalcium;
    [SerializeField] UnityEvent OnTakenCopper;

    [Header("Settings")]
    [SerializeField] float duration = 1f;
    [SerializeField] Color lithiumFireColor;
    [SerializeField] Color sodiumFireColor;
    [SerializeField] Color potassiumFireColor;
    [SerializeField] Color calciumFireColor;
    [SerializeField] Color copperFireColor;

    public void Step2_PickUpCottonStick()
    {
        MoveToTarget(cottonPickedUpLoc, OnCottonPickedUp);
    }

    public void Step3_TakeLithiumSalt()
    {
        TakeSalt(lithiumTakingLoc, OnTakenLithium, lithiumFireColor);
    }

    public void Step4_TakeSodiumSalt()
    {
        TakeSalt(sodiumTakingLoc, OnTakenSodium, sodiumFireColor);
    }

    public void Step5_TakePotassiumSalt()
    {
        TakeSalt(potassiumTakingLoc, OnTakenPotassium, potassiumFireColor);
    }

    public void Step6_TakeCopperSalt()
    {
        TakeSalt(copperTakingLoc, OnTakenCopper, copperFireColor);
    }

    public void Step7_TakeCalciumSalt()
    {
        TakeSalt(calciumTakingLoc, OnTakenCalcium, calciumFireColor);
    }


    public void BurnSalt(Color color, UnityEvent e)
    {
        cottonStick.DORotate(burnSaltLoc.rotation.eulerAngles, duration);
        cottonStick.DOMove(burnSaltLoc.position, duration).OnComplete(() =>
        {
            cottonFire.gameObject.SetActive(true);
            cottonFire.material.color = color;

            e.Invoke();
        });
    }
    

    private void TakeSalt(Transform target, UnityEvent e, Color color)
    {
        cottonFire.gameObject.SetActive(false);

        cottonStick.DORotate(target.rotation.eulerAngles, duration);
        cottonStick.DOMove(target.position, duration).OnComplete(() =>
        {
            cottonStick.DORotate(cottonPickedUpLoc.rotation.eulerAngles, duration);
            cottonStick.DOMove(cottonPickedUpLoc.position, duration).OnComplete(() =>
            {
                BurnSalt(color, e);
            });
        });
    }

    private void MoveToTarget(Transform target, UnityEvent e = null)
    {
        cottonStick.DORotate(target.rotation.eulerAngles, duration);
        cottonStick.DOMove(target.position, duration).OnComplete(() =>
        {
            if(e != null)
                e?.Invoke();
        });
    }
}
