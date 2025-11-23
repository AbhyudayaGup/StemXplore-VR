using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class GameManager : MonoBehaviour
{
    public static GameManager Instance;

    [Header("SFX")]
    public AudioClip laserSFX;

    [Header("References")]
    public AudioSource sfxSource;

    private void Awake()
    {
        if(Instance == null)
        {
            Instance = this;
            DontDestroyOnLoad(gameObject);
        }
        else
        {
            Destroy(gameObject);
        }
    }

    public void PlayerSFX(AudioClip clip, float volume = 1f)
    {
        sfxSource.volume = volume;
        sfxSource.PlayOneShot(clip);
    }
}
