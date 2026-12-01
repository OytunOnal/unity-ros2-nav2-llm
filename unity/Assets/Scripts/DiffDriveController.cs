using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;

// Differential drive for an imported URDF robot: turns /cmd_vel (Twist) into left and right
// wheel speeds and drives the wheel ArticulationBody joints, so physics moves the robot.
public class DiffDriveController : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] string topic = "cmd_vel";
    [SerializeField] float commandTimeout = 0.5f; // stop if no command arrives for this long

    [Header("Robot geometry (TurtleBot3 Waffle URDF)")]
    [SerializeField] ArticulationBody leftWheel;
    [SerializeField] ArticulationBody rightWheel;
    [SerializeField] float wheelRadius = 0.033f;     // m
    [SerializeField] float wheelSeparation = 0.288f; // m, distance between the wheels

    [Header("Limits (linear matches Nav2 velocity_smoother defaults; angular is lower, keep Nav2 in sync)")]
    [SerializeField] float maxLinearSpeed = 0.5f;    // m/s
    [SerializeField] float maxAngularSpeed = 1.0f;   // rad/s, below Nav2 default 2.0: smoother turns
    [SerializeField] float maxLinearAccel = 3.0f;    // m/s^2
    [SerializeField] float maxAngularAccel = 2.5f;   // rad/s^2, below Nav2 default 3.5: smoother turns

    [Header("Wheel drive")]
    [SerializeField] float driveDamping = 100f;
    [SerializeField] float driveForceLimit = 10f;
    [Tooltip("Flip if the robot drives backwards: depends on how the importer oriented the wheel joints.")]
    [SerializeField] float wheelDirection = 1f;

    float linearX;   // m/s, ROS forward (latest command)
    float angularZ;  // rad/s, ROS counter-clockwise seen from above (turn left)
    float lastCommandTime = float.NegativeInfinity;

    float currentLinear;   // what the robot is actually asked to do this step, after limits
    float currentAngular;

    // Read by WheelOdometryPublisher, so the geometry is defined in one place.
    public ArticulationBody LeftWheel => leftWheel;
    public ArticulationBody RightWheel => rightWheel;
    public float WheelRadius => wheelRadius;
    public float WheelSeparation => wheelSeparation;
    public float WheelDirection => wheelDirection;

    void Awake()
    {
        if (leftWheel == null) leftWheel = FindWheel("wheel_left_link");
        if (rightWheel == null) rightWheel = FindWheel("wheel_right_link");
        ConfigureDrive(leftWheel);
        ConfigureDrive(rightWheel);
    }

    void Start()
    {
        ROSConnection.GetOrCreateInstance().Subscribe<TwistMsg>(topic, msg =>
            SetCommand((float)msg.linear.x, (float)msg.angular.z));
    }

    // Public so a command can also come from code or a test, not only from ROS.
    public void SetCommand(float linear, float angular)
    {
        linearX = linear;
        angularZ = angular;
        lastCommandTime = Time.time;
    }

    void FixedUpdate()
    {
        float targetV = linearX, targetW = angularZ;
        if (Time.time - lastCommandTime > commandTimeout)
            targetV = targetW = 0f;

        // Speed limit: a command above what the robot can do is clamped, not obeyed.
        targetV = Mathf.Clamp(targetV, -maxLinearSpeed, maxLinearSpeed);
        targetW = Mathf.Clamp(targetW, -maxAngularSpeed, maxAngularSpeed);

        // Acceleration limit: ramp toward the target instead of jumping, so the robot does not jerk or rock.
        float dt = Time.fixedDeltaTime;
        currentLinear = Mathf.MoveTowards(currentLinear, targetV, maxLinearAccel * dt);
        currentAngular = Mathf.MoveTowards(currentAngular, targetW, maxAngularAccel * dt);
        float v = currentLinear, w = currentAngular;

        // Differential drive kinematics (ROS convention): turning left (w > 0) needs the right
        // wheel to go faster than the left one.
        float leftSpeed = v - w * wheelSeparation / 2f;  // m/s at the tire
        float rightSpeed = v + w * wheelSeparation / 2f;

        SetWheelSpeed(leftWheel, leftSpeed);
        SetWheelSpeed(rightWheel, rightSpeed);
    }

    void SetWheelSpeed(ArticulationBody wheel, float surfaceSpeed)
    {
        var drive = wheel.xDrive;
        // Tire speed (m/s) -> wheel spin (rad/s) -> ArticulationDrive uses degrees per second.
        drive.targetVelocity = wheelDirection * surfaceSpeed / wheelRadius * Mathf.Rad2Deg;
        wheel.xDrive = drive;
    }

    void ConfigureDrive(ArticulationBody wheel)
    {
        var drive = wheel.xDrive;
        drive.stiffness = 0f;            // no position target: pure velocity control
        drive.damping = driveDamping;    // how hard it pushes toward targetVelocity
        drive.forceLimit = driveForceLimit;
        wheel.xDrive = drive;
    }

    ArticulationBody FindWheel(string linkName)
    {
        foreach (var body in GetComponentsInChildren<ArticulationBody>())
            if (body.name == linkName) return body;
        Debug.LogError($"{nameof(DiffDriveController)}: wheel link '{linkName}' not found", this);
        return null;
    }
}
