using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Events;

public class OnPhysicsInteraction : MonoBehaviour
{
    public UnityEvent<GameObject, Collision> CollisionEnter, CollisionStay, CollisionExit;
    public UnityEvent<GameObject, Collider> TriggerEnter, TriggerStay, TriggerExit;


    private void OnCollisionEnter(Collision collision)
    {
        CollisionEnter.Invoke(gameObject, collision);
    }

    private void OnCollisionStay(Collision collision)
    {
        CollisionStay.Invoke(gameObject, collision);
    }

    private void OnCollisionExit(Collision collision)
    {
        CollisionExit.Invoke(gameObject, collision);
    }

    private void OnTriggerEnter(Collider other)
    {
        TriggerEnter.Invoke(gameObject, other);
    }

    private void OnTriggerStay(Collider other)
    {
        TriggerStay.Invoke(gameObject, other);
    }

    private void OnTriggerExit(Collider other)
    {
        TriggerExit.Invoke(gameObject, other);
    }
}
