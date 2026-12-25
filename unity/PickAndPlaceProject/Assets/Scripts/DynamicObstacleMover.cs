using UnityEngine;

/// Moves a dynamic obstacle back and forth and exposes its world-space velocity for IVPF.
public class DynamicObstacleMover : MonoBehaviour
{
    public Vector3 moveAxis = new Vector3(1f, 0f, 0f);
    public float amplitude = 0.25f;   // metres from start position
    public float speed = 0.8f;        // rad/sec
    public float phaseOffset = 0f;

    public Vector3 CurrentVelocity { get; private set; }

    Vector3 startPos;

    void Start()
    {
        startPos = transform.position;
    }

    void Update()
    {
        Vector3 dir = moveAxis.normalized;
        float phase = Time.time * speed + phaseOffset;
        transform.position = startPos + dir * (Mathf.Sin(phase) * amplitude);

        // Exact time derivative of sin(t * speed + phase) * amplitude
        CurrentVelocity = dir * (Mathf.Cos(phase) * amplitude * speed);
    }
}