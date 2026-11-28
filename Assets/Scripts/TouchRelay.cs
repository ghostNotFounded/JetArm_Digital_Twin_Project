using UnityEngine;

public class TouchRelay : MonoBehaviour
{
    public ReachAgent agent;
    public JetArmController controller;

    private void Awake()
    {
        if (agent == null)
            agent = GetComponentInParent<ReachAgent>();
        if (controller == null)
            controller = GetComponentInParent<JetArmController>();
    }

    private void OnTriggerEnter(Collider c)
    {
        if (c.CompareTag("Target"))
        {
            if (agent != null) agent.OnTouchTarget();
        }
        else if (c.CompareTag("Table") || c.name.ToLower().Contains("table") || c.name.ToLower().Contains("floor"))
        {
            if (agent != null) agent.OnTouchTable();
            if (controller != null && controller.enableTableCollisionProtection)
            {
                controller.OnTableCollisionDetected(0f, gameObject.name);
            }
        }
    }
}