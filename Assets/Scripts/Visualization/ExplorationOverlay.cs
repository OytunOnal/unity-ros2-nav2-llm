using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;

// Draws what the explorer and Nav2 are thinking, on top of the real apartment:
// - frontier cells (geometry_msgs/PoseArray on explore/frontier_cells), the edge of the known map
// - the explorer's current goal (PoseArray with 0 or 1 pose on explore/goal), an orange ball
// - Nav2's planned route (nav_msgs/Path on /plan)
// The explorer also publishes visualization_msgs/MarkerArray for rviz2, but the Marker definition in
// ROS-TCP-Connector predates ROS 2's extra Marker fields and cannot read it, so Unity uses PoseArray.
public class ExplorationOverlay : MonoBehaviour
{
    [SerializeField] string frontierTopic = "explore/frontier_cells";
    [SerializeField] string goalTopic = "explore/goal";
    [SerializeField] float cellSize = 0.05f;                     // map resolution
    [SerializeField] string planTopic = "plan";
    [SerializeField] float height = 0.05f;
    [SerializeField] Color frontierColor = new Color(0.1f, 1f, 0.6f, 0.9f);
    [SerializeField] Color goalColor = new Color(1f, 0.6f, 0f, 1f);
    [SerializeField] Color planColor = new Color(1f, 0.9f, 0.2f, 0.95f);

    public int FrontierCells { get; private set; }
    public Vector3? Goal { get; private set; }

    MeshFilter frontierMesh;
    GameObject goalBall;
    LineRenderer plan;
    readonly List<Vector3> planPoints = new List<Vector3>();
    int planStart;          // index of the first plan point still ahead of the robot
    Transform robot;        // the robot body that physics moves (articulation root)

    void Start()
    {
        var f = new GameObject("Frontiers");
        f.transform.SetParent(transform, false);
        frontierMesh = f.AddComponent<MeshFilter>();
        f.AddComponent<MeshRenderer>().sharedMaterial = RosToUnity.OverlayMaterial(Color.white);

        goalBall = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        goalBall.name = "Explorer goal";
        goalBall.transform.SetParent(transform, false);
        goalBall.transform.localScale = Vector3.one * 0.18f;
        Destroy(goalBall.GetComponent<Collider>());   // must not block the lidar
        goalBall.GetComponent<Renderer>().sharedMaterial = RosToUnity.OverlayMaterial(goalColor);
        goalBall.SetActive(false);

        var p = new GameObject("Planned path");
        p.transform.SetParent(transform, false);
        plan = p.AddComponent<LineRenderer>();
        plan.sharedMaterial = RosToUnity.OverlayMaterial(Color.white);
        plan.startColor = plan.endColor = planColor;
        plan.startWidth = plan.endWidth = 0.035f;
        plan.positionCount = 0;
        plan.numCornerVertices = 2;

        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<PoseArrayMsg>(frontierTopic, OnFrontierCells);
        ros.Subscribe<PoseArrayMsg>(goalTopic, OnGoal);
        ros.Subscribe<PathMsg>(planTopic, OnPlan);

        var drive = FindFirstObjectByType<DiffDriveController>();
        if (drive != null)
            foreach (var ab in drive.GetComponentsInChildren<ArticulationBody>())
                if (ab.isRoot) { robot = ab.transform; break; }
    }

    void OnFrontierCells(PoseArrayMsg msg)
    {
        var vertices = new List<Vector3>(msg.poses.Length * 4);
        var colors = new List<Color>(msg.poses.Length * 4);
        var triangles = new List<int>(msg.poses.Length * 6);
        float half = cellSize * 0.5f;
        foreach (var pose in msg.poses)
        {
            var c = RosToUnity.Point(pose.position.x, pose.position.y, height);
            int i = vertices.Count;
            vertices.Add(c + new Vector3(-half, 0, -half));
            vertices.Add(c + new Vector3(half, 0, -half));
            vertices.Add(c + new Vector3(-half, 0, half));
            vertices.Add(c + new Vector3(half, 0, half));
            for (int k = 0; k < 4; k++) colors.Add(frontierColor);
            triangles.AddRange(new[] { i, i + 2, i + 1, i + 1, i + 2, i + 3 });
        }

        var mesh = frontierMesh.sharedMesh != null ? frontierMesh.sharedMesh : new Mesh();
        mesh.Clear();
        mesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        mesh.SetVertices(vertices);
        mesh.SetColors(colors);
        mesh.SetTriangles(triangles, 0);
        frontierMesh.sharedMesh = mesh;
        FrontierCells = msg.poses.Length;
    }

    void OnGoal(PoseArrayMsg msg)
    {
        Goal = msg.poses.Length > 0
            ? RosToUnity.Point(msg.poses[0].position.x, msg.poses[0].position.y, 0.15)
            : (Vector3?)null;
        goalBall.SetActive(Goal.HasValue);
        if (Goal.HasValue) goalBall.transform.position = Goal.Value;
    }

    void OnPlan(PathMsg msg)
    {
        planPoints.Clear();
        foreach (var pose in msg.poses)
            planPoints.Add(RosToUnity.Point(pose.pose.position.x, pose.pose.position.y, height + 0.01f));
        planStart = 0;
        DrawRemainingPlan();
    }

    // Nav2 publishes a new plan only when it replans, which with the current behavior tree is only when
    // the route gets blocked. Draw just the part still ahead of the robot, so the line shrinks as it drives.
    void Update()
    {
        if (planPoints.Count > 0) DrawRemainingPlan();
    }

    void DrawRemainingPlan()
    {
        if (robot != null)
        {
            // Walk forward from the last match: the closest point within the next 1.5 m of path.
            Vector3 r = robot.position;
            int best = planStart;
            float bestDist = float.MaxValue, walked = 0f;
            for (int i = planStart; i < planPoints.Count && walked < 1.5f; i++)
            {
                if (i > planStart) walked += Vector3.Distance(planPoints[i - 1], planPoints[i]);
                float d = (planPoints[i].x - r.x) * (planPoints[i].x - r.x) + (planPoints[i].z - r.z) * (planPoints[i].z - r.z);
                if (d < bestDist) { bestDist = d; best = i; }
            }
            planStart = best;
        }
        int n = planPoints.Count - planStart;
        plan.positionCount = n;
        for (int i = 0; i < n; i++) plan.SetPosition(i, planPoints[planStart + i]);
    }
}
