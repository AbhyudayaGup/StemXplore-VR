using Unity.VisualScripting;
using UnityEngine;

public class TestPlayerController : MonoBehaviour
{
    [Header("Movement")]
    public float moveSpeed = 6f;
    public float mouseSensitivity = 200f;

    [Header("References")]
    public Transform cameraTransform;      // The player camera
    public Transform rayOrigin;
    public Rigidbody rb;// Point from which ray is cast

    private float xRotation = 0f;

    private int interactiveLayerMask;

    void Start()
    {
        Cursor.lockState = CursorLockMode.Locked;
        interactiveLayerMask = LayerMask.GetMask("Interactive");
    }

    void Update()
    {
        HandleMovement();
        HandleMouseLook();
        HandleInteractionRaycast();
    }

    // ---------------------- MOVEMENT ----------------------
    void HandleMovement()
    {
        float x = Input.GetAxisRaw("Horizontal");  // A/D
        float z = Input.GetAxisRaw("Vertical");    // W/S

        Vector3 move = (transform.right * x + transform.forward * z).normalized;
        rb.MovePosition(rb.position + move * moveSpeed * Time.deltaTime);
    }

    // ---------------------- MOUSE LOOK ----------------------
    void HandleMouseLook()
    {
        float mouseX = Input.GetAxis("Mouse X") * mouseSensitivity * Time.deltaTime;
        float mouseY = Input.GetAxis("Mouse Y") * mouseSensitivity * Time.deltaTime;

        xRotation -= mouseY;
        xRotation = Mathf.Clamp(xRotation, -80f, 80f);

        cameraTransform.localRotation = Quaternion.Euler(xRotation, 0f, 0f);
        transform.Rotate(Vector3.up * mouseX);
    }

    // ---------------------- INTERACTION (RAYCAST) ----------------------
    void HandleInteractionRaycast()
    {
        RaycastHit hit;
        if (Physics.Raycast(rayOrigin.position, rayOrigin.forward, out hit, 10f, interactiveLayerMask))
        {
            if (Input.GetMouseButtonDown(0)) // Left click
            {
                // Try get Prism
                var prism = hit.collider.GetComponent<Prism>();
                if (prism != null)
                {
                    prism.OnPointerClick();
                }

                // Try get MoveFromPoint_A_To_B
                var mover = hit.collider.GetComponent<MoveFromPoint_A_To_B>();
                if (mover != null)
                {
                    mover.OnPointerClick();
                }

                // Try get Prism
                var btn = hit.collider.GetComponent<Button>();
                if (btn != null)
                {
                    btn.OnPointerClick();
                }

                // Try get Laser
                var laser = hit.collider.GetComponent<Laser>();
                if (laser != null)
                {
                    laser.OnPointerClick();
                }
            }
        }
    }
}
