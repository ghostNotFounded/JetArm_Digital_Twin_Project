using UnityEngine;

public class CameraSwitcher : MonoBehaviour
{
    public Transform target;
    public Camera mainCam;

    private int currentView = 0;
    
    // Front View, Top View, 45 Degree View (relative to target)
    private readonly Vector3[] offsets = {
        new Vector3(0f, 0.5f, 0.8f),    // Front (assuming arm looks along Z)
        new Vector3(0f, 1.0f, 0.2f),    // Top
        new Vector3(0.6f, 0.6f, 0.6f)   // 45 Degree (closer)
    };

    private void Start()
    {
        if (mainCam == null)
            mainCam = Camera.main;

        if (target == null)
        {
            var agent = FindObjectOfType<ReachAgent>();
            if (agent != null)
            {
                target = agent.robotBase != null ? agent.robotBase : agent.transform;
            }
            else
            {
                target = this.transform;
            }
        }
        
        UpdateCameraPosition();
    }

    private void Update()
    {
        if (Input.GetKeyDown(KeyCode.Tab))
        {
            currentView = (currentView + 1) % offsets.Length;
            UpdateCameraPosition();
        }
    }

    private void UpdateCameraPosition()
    {
        if (mainCam == null || target == null) return;

        mainCam.transform.position = target.position + target.TransformDirection(offsets[currentView]);
        mainCam.transform.LookAt(target.position + Vector3.up * 0.3f);
    }
}
