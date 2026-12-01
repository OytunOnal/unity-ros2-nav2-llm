using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

// The robot's true pose, straight from the simulator, in the ROS map frame. A real robot cannot know this;
// it is here only to measure how wrong the robot's own estimate (AMCL on /amcl_pose) is, and how close it
// really got to a goal. Nothing on the navigation side may subscribe to it.
//   /ground_truth/pose  geometry_msgs/PoseStamped, frame "map"
// Map frame: SLAM put it where the robot started, the Unity origin facing +Z, so map x = Unity z and
// map y = -Unity x (the same convention as SimLab > Export Furniture for ROS).
public class GroundTruthPublisher : MonoBehaviour
{
    [SerializeField] string topic = "ground_truth/pose";
    [SerializeField] float publishRate = 10f;   // Hz
    // The part that actually moves. The robot's top object stays where it was placed; physics moves the
    // articulation root (base_link) under it. Empty = find that root automatically.
    [SerializeField] Transform body;

    ROSConnection ros;
    float nextPublishTime;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PoseStampedMsg>(topic);
        if (body == null)
            foreach (var ab in GetComponentsInChildren<ArticulationBody>())
                if (ab.isRoot) { body = ab.transform; break; }
        if (body == null) body = transform;
    }

    void Update()
    {
        if (Time.time < nextPublishTime) return;
        nextPublishTime = Time.time + 1f / publishRate;

        Vector3 p = body.position, f = body.forward;
        float yaw = Mathf.Atan2(-f.x, f.z);
        var msg = new PoseStampedMsg
        {
            header = new HeaderMsg { frame_id = "map", stamp = RosTime.Now() },
            pose = new PoseMsg
            {
                position = new PointMsg(p.z, -p.x, 0.0),
                orientation = new QuaternionMsg(0.0, 0.0, Mathf.Sin(yaw / 2f), Mathf.Cos(yaw / 2f)),
            },
        };
        ros.Publish(topic, msg);
    }
}
