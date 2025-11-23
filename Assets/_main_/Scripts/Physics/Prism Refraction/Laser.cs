using DG.Tweening;
using System.Collections;
using System.Collections.Generic;
using TMPro;
using Unity.VisualScripting;
using UnityEngine;
using UnityEngine.Events;
using UnityEngine.PlayerLoop;
using static UnityEngine.GraphicsBuffer;
using static UnityEngine.UI.Image;

public class Laser : MonoBehaviour
{
    [Header("=== Settings")]
    public bool on = false;
    [SerializeField] UnityEvent OnPlayerClick;

    [Header("=== Hiearchy References")]
    [SerializeField] Light laserLight;
    [SerializeField] Material beamMaterial;
    [SerializeField] GameObject beam, lightObject;
    [SerializeField] GameObject rainbow, bentLaser, arrow;
    [SerializeField] TMP_Text toggleLightText, toggleLightNTorchText;

    [Header("=== Style")]
    [SerializeField] Color lightColor;

    private bool isGazing = false, isTorch = true;
    private GameObject showObj;

    // Start is called before the first frame update
    void Start()
    {
        showObj = rainbow;
        UpdateColor();
    }

    private void OnValidate()
    {
        UpdateColor();
        UpdateLight();
    }

    // Update is called once per frame
    void Update()
    {
        if (isGazing && (Input.GetKeyDown(KeyCode.JoystickButton0) || Input.GetKeyDown(KeyCode.JoystickButton14)))
        {
            OnPlayerClick.Invoke();
            arrow.SetActive(false);
        }
    }

    private void UpdateLight()
    {
        showObj.SetActive(on);
        lightObject.SetActive(on);
        beam.SetActive(on);
    }

    private void UpdateColor()
    {
        laserLight.color = lightColor;
        beamMaterial.color = lightColor;
    }

    public void OnPointerEnter()
    {
        isGazing = true;
    }

    public void OnPointerExit()
    {
        isGazing = false;
    }

    public void OnPointerClick()
    {
        OnPlayerClick.Invoke();
        arrow.SetActive(false);
    }

    public void ToggleLight()
    {
        on = !on;

        if(on)
        {
            toggleLightText.text = isTorch ? "As you can see, the white light got split into 7 spectrums. You can remember these with the acronym VIBGYOR where light gets split in order of its wavelength. Due to the differences in their wavelength the light gets bent at different angles and thus gets split." : "As you can see, when the laser light passes through the prism, it does not split into different colors like white light. This is because a laser light is monochromatic, meaning it consists of only one wavelength (or color). Since all the light waves have the same wavelength, they bend at the same angle when passing through the prism, and hence no dispersion or spectrum is formed.";
        }
        else
        {
            toggleLightText.text = isTorch ? "Now try turning on the torch and passing its light through the prism.": "Now try turning on the Laser and passing its light through the prism.";
        }

        GameManager.Instance?.PlayerSFX(GameManager.Instance.laserSFX, 0.5f);
        UpdateLight();
        UpdateColor();
    }

    public void ToggleLaserNTorch()
    {
        isTorch = !isTorch;
        toggleLightNTorchText.text = isTorch ? "Switch to Laser" : "Switch to Torch";
        on = true;
        ToggleLight();

        lightColor = isTorch ? Color.white : Color.red;
        showObj = isTorch ? rainbow : bentLaser;
    }
}
