using System.IO;
using Unity.Robotics.UrdfImporter;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Imports the TurtleBot3 Waffle URDF and fixes what URDF-Importer 0.5.2 gets wrong on Unity 6 + URP,
// so the robot drives correctly on its wheels. Every fix is safe to run again.
//
//   SimLab > Import TurtleBot3          import Assets/URDF/turtlebot3_waffle.urdf, then apply all fixes
//   SimLab > Apply TurtleBot3 Fixes     apply the fixes to the robot already in the scene
public static class TurtleBot3Importer
{
    const string UrdfPath = "URDF/turtlebot3_waffle.urdf";   // relative to Assets/
    const string RobotName = "turtlebot3_waffle";
    const string PhysicsMaterialFolder = "Assets/URDF";

    // Frame-only links: no <inertial> and no collider in the URDF.
    static readonly string[] FrameLinks =
    {
        "camera_link", "camera_depth_frame", "camera_depth_optical_frame",
        "camera_rgb_frame", "camera_rgb_optical_frame", "imu_link",
    };

    const float FrameLinkMass = 0.001f;
    const float CasterRadius = 0.01f;
    const int SolverIterations = 30;
    const int SolverVelocityIterations = 10;
    const float RecommendedFixedTimestep = 0.01f;

    [MenuItem("SimLab/Import TurtleBot3")]
    public static void Import()
    {
        if (GameObject.Find(RobotName) != null)
        {
            Debug.LogWarning($"[TurtleBot3Importer] '{RobotName}' is already in the scene. Use 'Apply TurtleBot3 Fixes' instead.");
            return;
        }

        var settings = ImportSettings.DefaultSettings();
        settings.chosenAxis = ImportSettings.axisType.yAxis; // ROS is Z-up, Unity is Y-up

        var urdf = Path.GetFullPath(Path.Combine(Application.dataPath, UrdfPath));
        GameObject robot = null;
        var import = UrdfRobotExtensions.Create(urdf, settings);
        while (import.MoveNext())
            robot = import.Current;

        if (robot == null)
        {
            Debug.LogError($"[TurtleBot3Importer] Import failed for {urdf}");
            return;
        }

        robot.transform.position = new Vector3(0f, 0.01f, 0f); // drop 1 cm onto the ground
        ApplyFixes(robot);
    }

    [MenuItem("SimLab/Apply TurtleBot3 Fixes")]
    public static void ApplyFixesToSceneRobot()
    {
        var robot = GameObject.Find(RobotName);
        if (robot == null)
        {
            Debug.LogError($"[TurtleBot3Importer] No '{RobotName}' in the scene.");
            return;
        }
        ApplyFixes(robot);
    }

    static void ApplyFixes(GameObject robot)
    {
        FixMaterials(robot);
        FixFrameLinks(robot);
        FixCastersAndWheels(robot);
        SetupDrive(robot);
        WarnAboutTimestep();

        var scene = EditorSceneManager.GetActiveScene();
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
        AssetDatabase.SaveAssets();
        Debug.Log("[TurtleBot3Importer] Fixes applied.");
    }

    // Built-in "Standard" materials render pink in URP. Two kinds show up:
    //  - standalone .mat files the URDF importer writes: switch their shader in place.
    //  - materials embedded in a mesh file (r200.dae): editing those does not stick, the next reimport
    //    (e.g. a fresh Library) restores them. Extract each one to a URP .mat next to the mesh, remap the
    //    model importer to it (stored in the .meta, so it survives reimports) and point the renderers at it.
    static void FixMaterials(GameObject robot)
    {
        var lit = Shader.Find("Universal Render Pipeline/Lit");
        var touchedModels = new System.Collections.Generic.HashSet<string>();

        foreach (var renderer in robot.GetComponentsInChildren<MeshRenderer>(true))
        {
            var materials = renderer.sharedMaterials;
            bool changed = false;
            for (int i = 0; i < materials.Length; i++)
            {
                var m = materials[i];
                if (m == null || m.shader.name != "Standard") continue;

                var path = AssetDatabase.GetAssetPath(m);
                if (path.EndsWith(".mat"))
                {
                    ConvertToUrp(m, m, lit);
                    EditorUtility.SetDirty(m);
                    continue;
                }
                materials[i] = ExtractEmbedded(m, path, lit);
                if (AssetImporter.GetAtPath(path) is ModelImporter) touchedModels.Add(path);
                changed = true;
            }
            if (changed) renderer.sharedMaterials = materials;
        }

        foreach (var path in touchedModels)
            AssetImporter.GetAtPath(path).SaveAndReimport();
    }

    // A material embedded in a model file: extract it to a URP .mat and remap the model to it (the caller
    // reimports the model once). Returns the extracted material.
    static Material ExtractEmbedded(Material m, string path, Shader lit)
    {
        var extractedPath = $"{Path.GetDirectoryName(path)}/{Path.GetFileNameWithoutExtension(path)}_{m.name}.mat"
            .Replace('\\', '/');
        var extracted = AssetDatabase.LoadAssetAtPath<Material>(extractedPath);
        if (extracted == null)
        {
            extracted = new Material(lit) { name = m.name };
            ConvertToUrp(m, extracted, lit);
            AssetDatabase.CreateAsset(extracted, extractedPath);
        }

        if (AssetImporter.GetAtPath(path) is ModelImporter model)
            model.AddRemap(new AssetImporter.SourceAssetIdentifier(typeof(Material), m.name), extracted);

        return extracted;
    }

    static void ConvertToUrp(Material source, Material target, Shader lit)
    {
        var color = source.HasProperty("_Color") ? source.GetColor("_Color") : Color.white;
        var texture = source.HasProperty("_MainTex") ? source.GetTexture("_MainTex") : null;
        target.shader = lit;
        target.SetColor("_BaseColor", color);
        if (texture != null) target.SetTexture("_BaseMap", texture);
    }

    // Links without <inertial> get 1 kg and, with no collider, an automatic inertia of 1 kg*m^2 per axis.
    // Five of them sit at the front, so the robot nose-dives and can barely turn.
    static void FixFrameLinks(GameObject robot)
    {
        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>())
        {
            if (System.Array.IndexOf(FrameLinks, body.name) < 0) continue;
            body.mass = FrameLinkMass;
            body.automaticInertiaTensor = false;
            body.inertiaTensor = Vector3.one * 1e-6f;
            body.inertiaTensorRotation = Quaternion.identity;
        }
    }

    // The caster box colliders end up about 2 cm above the ground, so the robot tips back and the base
    // drags. Replace them with frictionless spheres level with the wheels, and give the wheels grip.
    static void FixCastersAndWheels(GameObject robot)
    {
        var noFriction = LoadOrCreateMaterial("CasterNoFriction", 0f, PhysicsMaterialCombine.Minimum);
        var grip = LoadOrCreateMaterial("WheelGrip", 1f, PhysicsMaterialCombine.Maximum);

        float groundY = float.PositiveInfinity;
        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>())
        {
            if (!body.name.StartsWith("wheel_")) continue;
            foreach (var c in body.GetComponentsInChildren<Collider>())
            {
                groundY = Mathf.Min(groundY, c.bounds.min.y);
                c.sharedMaterial = grip;
            }
        }

        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>())
        {
            if (!body.name.StartsWith("caster_")) continue;
            foreach (var box in body.GetComponentsInChildren<BoxCollider>())
                box.enabled = false;

            var sphere = body.GetComponent<SphereCollider>();
            if (sphere == null) sphere = body.gameObject.AddComponent<SphereCollider>();
            sphere.radius = CasterRadius / Mathf.Max(body.transform.lossyScale.x, 1e-6f);
            var center = body.transform.position;
            center.y = groundY + CasterRadius;
            sphere.center = body.transform.InverseTransformPoint(center);
            sphere.sharedMaterial = noFriction;
        }
    }

    // Swap the importer's keyboard joint controller for our /cmd_vel differential drive, add wheel odometry
    // and the lidar, and give the articulation solver enough iterations to keep the wheels at their target speed.
    static void SetupDrive(GameObject robot)
    {
        var keyboardController = robot.GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
        if (keyboardController != null) keyboardController.enabled = false;

        if (robot.GetComponent<DiffDriveController>() == null)
            robot.AddComponent<DiffDriveController>();
        if (robot.GetComponent<WheelOdometryPublisher>() == null)
            robot.AddComponent<WheelOdometryPublisher>();

        foreach (var t in robot.GetComponentsInChildren<Transform>())
            if (t.name == "base_scan" && t.GetComponent<LaserScanSensor>() == null)
                t.gameObject.AddComponent<LaserScanSensor>();

        foreach (var body in robot.GetComponentsInChildren<ArticulationBody>())
        {
            body.solverIterations = SolverIterations;
            body.solverVelocityIterations = SolverVelocityIterations;
        }
    }

    static void WarnAboutTimestep()
    {
        if (Time.fixedDeltaTime > RecommendedFixedTimestep + 1e-4f)
            Debug.LogWarning($"[TurtleBot3Importer] Fixed Timestep is {Time.fixedDeltaTime}s. " +
                             $"Set it to {RecommendedFixedTimestep}s (Project Settings > Time): at 0.02s the wheels " +
                             "do not reach their target speed.");
    }

    static PhysicsMaterial LoadOrCreateMaterial(string name, float friction, PhysicsMaterialCombine combine)
    {
        var path = $"{PhysicsMaterialFolder}/{name}.physicMaterial";
        var m = AssetDatabase.LoadAssetAtPath<PhysicsMaterial>(path);
        if (m == null)
        {
            m = new PhysicsMaterial(name);
            AssetDatabase.CreateAsset(m, path);
        }
        m.staticFriction = friction;
        m.dynamicFriction = friction;
        m.frictionCombine = combine;
        EditorUtility.SetDirty(m);
        return m;
    }
}
