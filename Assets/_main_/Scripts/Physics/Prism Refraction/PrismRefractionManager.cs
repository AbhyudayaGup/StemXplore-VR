using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class PrismRefractionManager : MonoBehaviour
{
    public static PrismRefractionManager Instance;


    private void Awake()
    {
        Instance = this;
    }
}
