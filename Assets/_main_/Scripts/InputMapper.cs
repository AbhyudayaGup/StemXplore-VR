using TMPro;
using UnityEngine;

public class KeycodeDetector : MonoBehaviour
{
    public TMP_Text display, movement;

    void Update()
    {
        // Loop through all possible keycodes
        foreach (KeyCode key in System.Enum.GetValues(typeof(KeyCode)))
        {
            if (Input.GetKeyDown(key))
            {
                display.text = "Key Pressed: " + key + " | KeyCode: " + (int)key;
            }
        }

        float x = Input.GetAxis("Horizontal");
        float y = Input.GetAxis("Vertical");

        movement.text = $"Horizontal : {x}, Vertical: {y}";
    }
}
