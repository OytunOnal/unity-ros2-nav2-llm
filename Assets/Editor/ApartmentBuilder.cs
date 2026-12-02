using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Builds the test apartment (8 x 6 m) in the open scene: floor, walls with doorways, and furniture from the
// Kenney Furniture Kit (CC0). This is the starting layout only: furniture has since been moved by hand in
// Room.unity, and the scene is the source of truth.
//
//   SimLab > Build Apartment                      only when the scene has no "Apartment" yet
//   SimLab > Rebuild Apartment (discards edits)   deletes the current apartment, hand edits included
//
// Layout in apartment coordinates (meters, x east, z north). The robot starts in the hallway, which is placed
// at the world origin, facing north. Kenney models face -Z (south) at yaw 0; Facing turns them.
// Robot routes keep at least ~0.75 m clear (robot 0.31 m wide, Nav2 inscribed radius 0.22 m).
//
//   z=6 +--------------------------------+------------------+
//       | bookcase  armchair  lamp  plant | wardrobe   bed  |
//       |                                 |           (head |
//       | TV  coffee     sofa             |           north)|
//       |     table  (faces the TV)     [door]      lamp    |
//   z=3 +-----------------------[door]---+--[door]---------+
//       | fridge                          |         plant    |
//       | stove     dining table        [door]  robot  bench|
//       | sink        + 3 chairs          |  mat  coat rack  |
//   z=0 +---------------------------------+----[front door]-+
//      x=0                               x=5               x=8
public static class ApartmentBuilder
{
    const string ModelFolder = "Assets/ThirdParty/KenneyFurnitureKit/Models";
    const float KenneyScale = 0.2f;              // Kenney units -> meters (a fridge comes out 1.84 m tall)
    const float WallHeight = 1.2f;               // cut-away height: walls block the lidar, camera sees over
    const float WallThickness = 0.1f;
    const float DoorWidth = 1.0f;                // robot 0.31 m wide + Nav2 inflation on both sides
    static readonly Vector3 HallwayCenter = new Vector3(6.5f, 0f, 1.5f); // goes to the world origin

    [MenuItem("SimLab/Build Apartment")]
    public static void Build()
    {
        if (GameObject.Find("Apartment") != null)
        {
            Debug.LogWarning("[ApartmentBuilder] The scene already has an Apartment (with hand edits). " +
                             "Use 'Rebuild Apartment (discards edits)' to start over.");
            return;
        }
        BuildFresh();
    }

    [MenuItem("SimLab/Rebuild Apartment (discards edits)")]
    public static void Rebuild()
    {
        var old = GameObject.Find("Apartment");
        if (old != null) Object.DestroyImmediate(old);
        BuildFresh();
    }

    static void BuildFresh()
    {
        SetKenneyImportScale();
        placed.Clear();

        var oldObstacles = GameObject.Find("Obstacles");   // the first 5 x 5 m test room
        if (oldObstacles != null) Object.DestroyImmediate(oldObstacles);

        var root = new GameObject("Apartment");
        root.transform.position = -HallwayCenter;

        BuildFloor(root);
        BuildWalls(root);
        PlaceFurniture(root);
        FrameCamera(root);

        var scene = EditorSceneManager.GetActiveScene();
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
        Debug.Log("[ApartmentBuilder] Apartment built.");
    }

    // The scene's Ground plane stays as the physics floor; this is only the look.
    static void BuildFloor(GameObject root)
    {
        var floorMat = LoadOrCreateMaterial("Assets/Settings/Floor.mat", new Color(0.55f, 0.47f, 0.38f));
        var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "Floor";
        floor.transform.SetParent(root.transform, false);
        floor.transform.localPosition = new Vector3(4f, -0.005f, 3f);
        floor.transform.localScale = new Vector3(8f, 0.01f, 6f);
        floor.GetComponent<Renderer>().sharedMaterial = floorMat;
        Object.DestroyImmediate(floor.GetComponent<Collider>());
    }

    static void BuildWalls(GameObject root)
    {
        var wallMat = LoadOrCreateMaterial("Assets/Settings/Wall.mat", new Color(0.86f, 0.85f, 0.82f));
        var walls = Group(root, "Walls");
        // Outer walls.
        WallX(walls, wallMat, z: 0f, x0: 0f, x1: 8f);
        WallX(walls, wallMat, z: 6f, x0: 0f, x1: 8f);
        WallZ(walls, wallMat, x: 0f, z0: 0f, z1: 6f);
        WallZ(walls, wallMat, x: 8f, z0: 0f, z1: 6f);
        // Inner walls, each with its doorways (start of the opening along the wall).
        WallX(walls, wallMat, z: 3f, x0: 0f, x1: 8f, doors: new[] { 3.5f, 5.8f });   // kitchen-living, hall-bedroom
        WallZ(walls, wallMat, x: 5f, z0: 0f, z1: 6f, doors: new[] { 1.0f, 4.0f });   // kitchen-hall, living-bedroom
    }

    // Positions are footprint centers in apartment coordinates (x 0-8, z 0-6), in meters.
    static void PlaceFurniture(GameObject root)
    {
        var furniture = Group(root, "Furniture");

        // Kitchen (x 0-5, z 0-3): appliance run on the west wall, dining table in the middle.
        Place(furniture, "kitchenFridge", "Fridge", 0.35f, 0.53f, Facing.East);
        Place(furniture, "kitchenStove", "Stove", 0.51f, 1.40f, Facing.East);
        Place(furniture, "kitchenSink", "Sink", 0.51f, 2.27f, Facing.East);
        Place(furniture, "table", "Dining table", 3.0f, 1.3f, Facing.South);
        Place(furniture, "chair", "Dining chair 1", 2.55f, 0.62f, Facing.North);
        Place(furniture, "chair", "Dining chair 2", 3.45f, 0.62f, Facing.North);
        Place(furniture, "chair", "Dining chair 3", 2.55f, 1.97f, Facing.South);

        // Living room (x 0-5, z 3-6): TV on the west wall, sofa facing it, coffee table between.
        Place(furniture, "cabinetTelevision", "TV stand", 0.31f, 4.5f, Facing.East);
        Place(furniture, "televisionModern", "TV", 0.31f, 4.5f, Facing.East, onTopOf: "TV stand");
        Place(furniture, "tableCoffee", "Coffee table", 1.7f, 4.4f, Facing.West);
        Place(furniture, "loungeSofa", "Sofa", 3.0f, 4.5f, Facing.West);
        Place(furniture, "loungeChair", "Armchair", 1.7f, 5.52f, Facing.South);
        Place(furniture, "bookcaseOpen", "Bookcase", 0.47f, 5.68f, Facing.South);
        Place(furniture, "lampRoundFloor", "Floor lamp", 2.75f, 5.75f, Facing.South);
        Place(furniture, "pottedPlant", "Living room plant", 4.6f, 5.6f, Facing.South);

        // Bedroom (x 5-8, z 3-6): bed with its head on the north wall, wardrobe in the north-west corner.
        Place(furniture, "bedSingle", "Bed", 7.35f, 4.82f, Facing.South);
        Place(furniture, "cabinetBedDrawer", "Nightstand", 6.45f, 5.7f, Facing.South);
        Place(furniture, "bookcaseClosedDoors", "Wardrobe", 5.47f, 5.68f, Facing.South);
        Place(furniture, "lampRoundFloor", "Bedroom lamp", 7.75f, 3.3f, Facing.South);

        // Hallway (x 5-8, z 0-3): front door in the south wall, the robot starts in the middle.
        Place(furniture, "doorwayFront", "Front door", 6.5f, 0.0f, Facing.North);
        Place(furniture, "rugDoormat", "Doormat", 6.5f, 0.35f, Facing.North, solid: false);
        Place(furniture, "coatRackStanding", "Coat rack", 7.6f, 0.4f, Facing.South);
        Place(furniture, "bench", "Hallway bench", 7.73f, 1.5f, Facing.West);
        Place(furniture, "pottedPlant", "Hallway plant", 5.3f, 2.65f, Facing.South);
    }

    // Top-down view of the whole apartment.
    static void FrameCamera(GameObject root)
    {
        var cam = Camera.main;
        if (cam != null)
        {
            cam.transform.SetPositionAndRotation(root.transform.TransformPoint(new Vector3(4f, 10f, 3f)),
                                                 Quaternion.Euler(90f, 0f, 0f));
            cam.orthographic = true;
            cam.orthographicSize = 3.4f;
        }
    }

    // Kenney models are authored in their own units; importing them at 0.2 makes them real size.
    static void SetKenneyImportScale()
    {
        foreach (var guid in AssetDatabase.FindAssets("t:Model", new[] { ModelFolder }))
        {
            var path = AssetDatabase.GUIDToAssetPath(guid);
            var importer = (ModelImporter)AssetImporter.GetAtPath(path);
            if (Mathf.Approximately(importer.globalScale, KenneyScale)) continue;
            importer.globalScale = KenneyScale;
            importer.SaveAndReimport();
        }
    }

    static readonly Dictionary<string, GameObject> placed = new Dictionary<string, GameObject>();

    // Which way the front of a model points. Kenney models face -Z (south) at yaw 0.
    enum Facing { South = 0, West = 90, North = 180, East = -90 }

    // Place a model so its footprint is centered on (x, z) in apartment coordinates, standing on the floor
    // (or on another placed object). Every mesh gets a MeshCollider so the lidar sees it.
    static void Place(Transform parent, string model, string label, float x, float z, Facing facing,
                      string onTopOf = null, bool solid = true)
    {
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>($"{ModelFolder}/{model}.fbx");
        if (prefab == null) { Debug.LogError($"[ApartmentBuilder] Missing model {model}"); return; }

        var go = (GameObject)PrefabUtility.InstantiatePrefab(prefab, parent);
        go.name = label;
        go.transform.localRotation = Quaternion.Euler(0f, (float)facing, 0f);
        go.transform.localPosition = Vector3.zero;

        var bounds = WorldBounds(go);
        var target = parent.TransformPoint(new Vector3(x, 0f, z));
        float baseY = parent.position.y;
        if (onTopOf != null && placed.TryGetValue(onTopOf, out var below))
            baseY = WorldBounds(below).max.y;
        go.transform.position += new Vector3(target.x - bounds.center.x, baseY - bounds.min.y, target.z - bounds.center.z);

        if (solid)
            foreach (var mf in go.GetComponentsInChildren<MeshFilter>())
                if (mf.GetComponent<Collider>() == null)
                    mf.gameObject.AddComponent<MeshCollider>().sharedMesh = mf.sharedMesh;

        GameObjectUtility.SetStaticEditorFlags(go, StaticEditorFlags.BatchingStatic | StaticEditorFlags.NavigationStatic);
        placed[label] = go;
    }

    static Bounds WorldBounds(GameObject go)
    {
        var renderers = go.GetComponentsInChildren<Renderer>();
        var b = renderers[0].bounds;
        foreach (var r in renderers) b.Encapsulate(r.bounds);
        return b;
    }

    // Wall along x at a given z, with door openings starting at the listed x positions.
    static void WallX(Transform parent, Material mat, float z, float x0, float x1, float[] doors = null)
    {
        foreach (var (a, b) in Segments(x0, x1, doors))
            Box(parent, mat, $"Wall z={z} x={a}-{b}", new Vector3((a + b) / 2f, WallHeight / 2f, z),
                new Vector3(b - a + WallThickness, WallHeight, WallThickness));
    }

    // Wall along z at a given x, with door openings starting at the listed z positions.
    static void WallZ(Transform parent, Material mat, float x, float z0, float z1, float[] doors = null)
    {
        foreach (var (a, b) in Segments(z0, z1, doors))
            Box(parent, mat, $"Wall x={x} z={a}-{b}", new Vector3(x, WallHeight / 2f, (a + b) / 2f),
                new Vector3(WallThickness, WallHeight, b - a + WallThickness));
    }

    static IEnumerable<(float, float)> Segments(float start, float end, float[] doors)
    {
        float cursor = start;
        if (doors != null)
            foreach (var d in doors)
            {
                if (d > cursor) yield return (cursor, d);
                cursor = d + DoorWidth;
            }
        if (end > cursor) yield return (cursor, end);
    }

    static void Box(Transform parent, Material mat, string name, Vector3 localCenter, Vector3 size)
    {
        var w = GameObject.CreatePrimitive(PrimitiveType.Cube);
        w.name = name;
        w.transform.SetParent(parent, false);
        w.transform.localPosition = localCenter;
        w.transform.localScale = size;
        w.GetComponent<Renderer>().sharedMaterial = mat;
        GameObjectUtility.SetStaticEditorFlags(w, StaticEditorFlags.BatchingStatic | StaticEditorFlags.NavigationStatic);
    }

    static Transform Group(GameObject root, string name)
    {
        var g = new GameObject(name);
        g.transform.SetParent(root.transform, false);
        return g.transform;
    }

    static Material LoadOrCreateMaterial(string path, Color color)
    {
        var m = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m == null)
        {
            m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            AssetDatabase.CreateAsset(m, path);
        }
        m.SetColor("_BaseColor", color);
        EditorUtility.SetDirty(m);
        return m;
    }
}
