using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

// A 2D lidar built from raycasts, publishing sensor_msgs/LaserScan like the TurtleBot3's LDS-01.
// Put it on the lidar link (base_scan). Rays go out horizontally, counter-clockwise from the robot's
// forward direction, which is the ROS convention (angle 0 = +X forward, positive = turning left).
public class LaserScanSensor : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] string topic = "scan";
    [SerializeField] string frameId = "base_scan";   // must match the URDF link name for TF later

    [Header("LDS-01 defaults (TurtleBot3)")]
    [SerializeField] int samples = 360;               // one ray per degree
    [SerializeField] float rangeMin = 0.12f;          // m
    [SerializeField] float rangeMax = 3.5f;           // m
    [SerializeField] float publishRate = 5f;          // Hz

    [Header("Debug")]
    [SerializeField] bool drawRays = true;

    [Tooltip("Orientation reference: the robot body. Its forward is ROS +X. Defaults to the articulation root.")]
    [SerializeField] Transform body;

    ROSConnection ros;
    float nextPublishTime;
    float[] ranges;

    void Start()
    {
        if (body == null)
        {
            var root = GetComponentInParent<ArticulationBody>()?.transform;
            while (root != null && root.parent != null && root.parent.GetComponent<ArticulationBody>() != null)
                root = root.parent;
            body = root != null ? root : transform;
        }

        ranges = new float[samples];
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<LaserScanMsg>(topic);
    }

    void FixedUpdate()
    {
        if (Time.time < nextPublishTime) return;
        nextPublishTime = Time.time + 1f / publishRate;

        Scan();
        ros.Publish(topic, BuildMessage());
    }

    void Scan()
    {
        Vector3 origin = transform.position;
        float increment = 2f * Mathf.PI / samples;

        for (int i = 0; i < samples; i++)
        {
            Vector3 dir = RayDirection(i * increment);

            // The ray starts inside the lidar's own collider; Unity's raycast ignores the collider it
            // starts in. range_min also skips anything closer, like the robot's own body.
            if (Physics.Raycast(origin, dir, out var hit, rangeMax) && hit.distance >= rangeMin)
                ranges[i] = hit.distance;
            else
                ranges[i] = float.PositiveInfinity; // ROS convention: nothing within range

            if (drawRays)
                Debug.DrawRay(origin, dir * (float.IsInfinity(ranges[i]) ? rangeMax : ranges[i]),
                    float.IsInfinity(ranges[i]) ? new Color(0f, 1f, 0f, 0.15f) : Color.red, 1f / publishRate);
        }
    }

    // ROS angle (CCW from forward, around up) -> Unity world direction.
    // ROS: x = cos(a) forward, y = sin(a) left. Unity: forward = +Z, left = -X.
    Vector3 RayDirection(float angle)
    {
        var local = new Vector3(-Mathf.Sin(angle), 0f, Mathf.Cos(angle));
        return body.TransformDirection(local);
    }

    LaserScanMsg BuildMessage()
    {
        float increment = 2f * Mathf.PI / samples;
        return new LaserScanMsg
        {
            header = new HeaderMsg(RosTime.Now(), frameId),
            angle_min = 0f,
            angle_max = increment * (samples - 1),
            angle_increment = increment,
            time_increment = 0f,               // all rays are cast in the same physics step
            scan_time = 1f / publishRate,
            range_min = rangeMin,
            range_max = rangeMax,
            ranges = (float[])ranges.Clone(),
            intensities = Array.Empty<float>(),
        };
    }
}
