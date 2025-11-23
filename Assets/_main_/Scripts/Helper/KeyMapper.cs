using UnityEngine;

public class KeyCodeLogger : MonoBehaviour
{
    void Update()
    {
        // Log joystick button presses
        for (int i = 0; i < 20; i++)
        {
            if (Input.GetKeyDown("joystick button " + i))
            {
                Debug.Log("Joystick button " + i + " pressed");
            }
        }

        // Try common Unity axes
        string[] axisNames = {
            "Horizontal", "Vertical",
            "Fire1", "Fire2", "Fire3",
            "Jump", "Mouse X", "Mouse Y",
            "Axis 1", "Axis 2", "Axis 3", "Axis 4", "Axis 5", "Axis 6"
        };

        foreach (var axis in axisNames)
        {
            float value = 0;
            try
            {
                value = Input.GetAxis(axis);
            }
            catch { continue; }

            if (Mathf.Abs(value) > 0.1f)
            {
                Debug.Log($"{axis}: {value}");
            }
        }
    }
}
