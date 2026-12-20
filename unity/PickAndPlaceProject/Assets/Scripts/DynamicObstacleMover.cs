using UnityEngine;

/// Moves a dynamic obstacle back and forth (or in a figure-8/orbit) near the robot arm.
public class DynamicObstacleMover : MonoBehaviour
{
    public Vector3 moveAxis = new Vector3(1f, 0f, 0f);
    public float amplitude = 0.25f;   // metres from start position
    public float speed = 0.8f;        // rad/sec (keep moderate so RRT has time to replan)
    public float phaseOffset = 0f;

    Vector3 startPos;

    void Start()
    {
        startPos = transform.position;
    }

    void Update()
    {
        float offset = Mathf.Sin(Time.time * speed + phaseOffset) * amplitude;
        transform.position = startPos + moveAxis.normalized * offset;
    }
}