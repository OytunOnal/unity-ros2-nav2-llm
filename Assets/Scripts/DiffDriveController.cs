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

    // The motors' limits, from the real TurtleBot3 Waffle's spec (ROBOTIS e-Manual). Nav2's velocity_smoother
    // uses the same numbers for what it commands (nav2_params.yaml); both copy the spec, not each other.
    [Header("Limits: the real TurtleBot3 Waffle (ROBOTIS e-Manual spec)")]
    [SerializeField] float maxLinearSpeed = 0.26f;   // m/s
    [SerializeField] float maxAngularSpeed = 1.82f;  // rad/s
    [SerializeField] float maxLinearAccel = 3.0f;    // m/s^2
    [SerializeField] float maxAngularAccel = 2.5f;   // rad/s^2, below Nav2 default 3.5: smoother turns

    [Header("Wheel drive")]
    [SerializeField] float driveDamping = 100f;
    [SerializeField] float driveForceLimit = 10f;
    [Tooltip("Flip if the robot drives backwards: depends on how the importer oriented the wheel joints.")]
    [SerializeField] float wheelDirection = 1f;

    [Header("Wheel speed loop (like the motor firmware)")]
    [Tooltip("The joint drive alone lags behind slow targets: 0.25 rad/s turns in place did not move the robot at all. " +
             "A PI loop on the measured wheel speed closes that gap, as a real motor controller does.")]
    [SerializeField] bool closedLoop = true;
    [SerializeField] float speedKp = 1.0f;        // extra target per unit of speed error
    [SerializeField] float speedKi = 10f;         // 1/s, how fast a steady error is wound out
    [SerializeField] float maxCorrection = 8f;    // rad/s, anti-windup clamp on the integral

    [Header("Physics accuracy")]
    [Tooltip("PhysX solver iterations for the robot's articulation. At Unity's defaults (6 / 1) the tire friction did " +
             "not converge and the wheels crept about 3% against the floor, so odometry overstated every distance and " +
             "turn and the SLAM map came out warped. 30 / 15 brings odometry within 0.4% of the true motion.")]
    [SerializeField] int solverIterations = 30;
    [SerializeField] int solverVelocityIterations = 15;

    float linearX;   // m/s, ROS forward (latest command)
    float angularZ;  // rad/s, ROS counter-clockwise seen from above (turn left)
    float lastCommandTime = float.NegativeInfinity;

    float currentLinear;   // what the robot is actually asked to do this step, after limits
    float currentAngular;
    float leftIntegral, rightIntegral;   // rad/s, the speed loop's accumulated correction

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
        foreach (var body in GetComponentsInChildren<ArticulationBody>())
        {
            if (!body.isRoot) continue;
            body.solverIterations = solverIterations;
            body.solverVelocityIterations = solverVelocityIterations;
        }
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

        // Tire speed (m/s) -> wheel spin (rad/s).
        SetWheelSpin(leftWheel, WheelCommand(leftSpeed / wheelRadius, MeasuredSpin(leftWheel), ref leftIntegral));
        SetWheelSpin(rightWheel, WheelCommand(rightSpeed / wheelRadius, MeasuredSpin(rightWheel), ref rightIntegral));
    }

    // The spin (rad/s) to ask the joint for so that the wheel really turns at `desired`: a PI loop on the
    // measured spin. Without closedLoop it asks for `desired` as is.
    float WheelCommand(float desired, float measured, ref float integral)
    {
        if (!closedLoop) return desired;
        if (Mathf.Approximately(desired, 0f))
        {
            integral = 0f;                           // stopping: let the drive brake, forget old corrections
            return 0f;
        }
        float error = desired - measured;
        integral = Mathf.Clamp(integral + speedKi * error * Time.fixedDeltaTime, -maxCorrection, maxCorrection);
        return desired + speedKp * error + integral;
    }

    float MeasuredSpin(ArticulationBody wheel) => wheelDirection * wheel.jointVelocity[0];   // rad/s, like an encoder

    void SetWheelSpin(ArticulationBody wheel, float radiansPerSecond)
    {
        var drive = wheel.xDrive;
        drive.targetVelocity = wheelDirection * radiansPerSecond * Mathf.Rad2Deg;   // ArticulationDrive uses degrees per second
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
