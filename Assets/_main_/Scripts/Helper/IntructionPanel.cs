using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem.XR;

public class IntructionPanel : MonoBehaviour
{
    [SerializeField] PlayerController controller;

    // Update is called once per frame
    void Update()
    {
        Vector3 camRotation = Camera.main.transform.forward;
        camRotation.y = 0;
        camRotation.Normalize();
        Vector3 newPos = controller.transform.position + camRotation * (new Vector3(4, 0.3f, 0).magnitude);
        transform.position = newPos;
    }
}
