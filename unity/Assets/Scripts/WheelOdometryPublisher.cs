using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;

// Wheel odometry, like the real robot's firmware: it only knows how far each wheel turned (encoder angle), integrates that
// into a pose estimate, and so drifts over time (the map->odom correction is Nav2's job, not ours).
// Publishes:
//   /odom          nav_msgs/Odometry       pose + velocity of base_footprint in the odom frame
//   /tf            odom -> base_footprint  the moving part of the TF tree
//   /joint_states  wheel angles            so robot_state_publisher can place the wheel links
// The fixed part of the tree (base_footprint -> base_link -> base_scan ...) comes from robot_state_publisher
// reading the URDF on the ROS side.
[RequireComponent(typeof(DiffDriveController))]
public class WheelOdometryPublisher : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] string odomTopic = "odom";
    [SerializeField] string jointStatesTopic = "joint_states";
    [SerializeField] string odomFrame = "odom";
    [SerializeField] string baseFrame = "base_footprint";   // URDF root link
    [SerializeField] string leftJointName = "wheel_left_joint";
    [SerializeField] string rightJointName = "wheel_right_joint";
    [SerializeField] float publishRate = 30f;               // Hz

    DiffDriveController drive;
    ROSConnection ros;
    float nextPublishTime;

    // Pose estimate in the odom frame, ROS convention: x forward, y left, yaw CCW.
    double x, y, yaw;
    double linearVelocity, angularVelocity;

    double previousLeft, previousRight;   // wheel angles (rad) at the last step
    bool hasPreviousAngles;

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<OdometryMsg>(odomTopic);
        ros.RegisterPublisher<TFMessageMsg>("tf");
        ros.RegisterPublisher<JointStateMsg>(jointStatesTopic);
    }

    void FixedUpdate()
    {
        Integrate(Time.fixedDeltaTime);

        if (Time.time < nextPublishTime) return;
        nextPublishTime = Time.time + 1f / publishRate;
        Publish();
    }

    void Integrate(float dt)
    {
        // Like a real wheel encoder: measure how far each wheel turned since the last step (joint angle
        // change), not its instantaneous speed. A sleeping articulation keeps reporting its last
        // jointVelocity, which made the estimate drift while the robot stood still; the angle does not change.
        double left = drive.WheelDirection * drive.LeftWheel.jointPosition[0];
        double right = drive.WheelDirection * drive.RightWheel.jointPosition[0];
        if (!hasPreviousAngles)
        {
            previousLeft = left;
            previousRight = right;
            hasPreviousAngles = true;
            return;
        }

        double r = drive.WheelRadius;
        double leftDistance = (left - previousLeft) * r;    // m rolled by each tire this step
        double rightDistance = (right - previousRight) * r;
        previousLeft = left;
        previousRight = right;

        // Inverse of the drive kinematics.
        double distance = (rightDistance + leftDistance) / 2.0;
        double turn = (rightDistance - leftDistance) / drive.WheelSeparation;

        // Integrate with the heading at the middle of the step (more accurate on curves).
        double midYaw = yaw + turn / 2.0;
        x += distance * System.Math.Cos(midYaw);
        y += distance * System.Math.Sin(midYaw);
        yaw += turn;

        linearVelocity = distance / dt;
        angularVelocity = turn / dt;
    }

    void Publish()
    {
        var stamp = RosTime.Now();
        var rotation = new QuaternionMsg(0, 0, System.Math.Sin(yaw / 2.0), System.Math.Cos(yaw / 2.0));

        var tf = new TransformStampedMsg(
            new HeaderMsg(stamp, odomFrame),
            baseFrame,
            new TransformMsg(new Vector3Msg(x, y, 0), rotation));
        ros.Publish("tf", new TFMessageMsg(new[] { tf }));

        var odom = new OdometryMsg(
            new HeaderMsg(stamp, odomFrame),
            baseFrame,
            new PoseWithCovarianceMsg(new PoseMsg(new PointMsg(x, y, 0), rotation), new double[36]),
            new TwistWithCovarianceMsg(
                new TwistMsg(new Vector3Msg(linearVelocity, 0, 0), new Vector3Msg(0, 0, angularVelocity)),
                new double[36]));
        ros.Publish(odomTopic, odom);

        var joints = new JointStateMsg(
            new HeaderMsg(stamp, ""),
            new[] { leftJointName, rightJointName },
            new double[]
            {
                drive.WheelDirection * drive.LeftWheel.jointPosition[0],
                drive.WheelDirection * drive.RightWheel.jointPosition[0],
            },
            new double[0],   // velocity: optional, and jointVelocity goes stale while the robot sleeps
            new double[0]);
        ros.Publish(jointStatesTopic, joints);
    }
}
