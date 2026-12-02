using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

// Look of the apartment, applied on top of the current scene without moving any furniture, so hand edits
// in the scene are kept. Safe to run again: it replaces its own "Dressing" group.
//
//   SimLab > Apply Apartment Dressing
//
// - Floors: one material per room (kitchen tiles, wood, bedroom carpet).
// - Rugs: under the coffee table and beside the bed, found by object name so they follow your layout.
//   Rugs get no collider: the robot drives over them and the lidar (13 cm up) does not see them.
// - Light: no sun (the outside light is off), a dim ambient fill, a ceiling light per room, and a glow in each
//   floor lamp.
public static class ApartmentDressing
{
    const string ModelFolder = "Assets/ThirdParty/KenneyFurnitureKit/Models";
    const float CeilingHeight = 2.3f;

    // Rooms in apartment coordinates (x0, z0, x1, z1), same as ApartmentBuilder.
    static readonly (string name, Rect area, Color floor)[] Rooms =
    {
        ("Kitchen", Rect.MinMaxRect(0f, 0f, 5f, 3f), new Color(0.66f, 0.66f, 0.64f)),   // light tiles
        ("Living room", Rect.MinMaxRect(0f, 3f, 5f, 6f), new Color(0.58f, 0.44f, 0.32f)), // warm wood
        ("Bedroom", Rect.MinMaxRect(5f, 3f, 8f, 6f), new Color(0.64f, 0.60f, 0.56f)),    // soft carpet
        ("Hallway", Rect.MinMaxRect(5f, 0f, 8f, 3f), new Color(0.50f, 0.38f, 0.28f)),    // darker wood
    };

    static readonly Color WarmLight = new Color(1f, 0.86f, 0.68f);
    static readonly Color LampLight = new Color(1f, 0.74f, 0.48f);

    [MenuItem("SimLab/Apply Apartment Dressing")]
    public static void Apply()
    {
        var apartment = GameObject.Find("Apartment");
        if (apartment == null) { Debug.LogError("[ApartmentDressing] No 'Apartment' in the scene."); return; }

        var old = apartment.transform.Find("Dressing");
        if (old != null) Object.DestroyImmediate(old.gameObject);
        var root = new GameObject("Dressing").transform;
        root.SetParent(apartment.transform, false);

        Floors(apartment.transform, root);
        Rugs(apartment.transform, root);
        Lights(apartment.transform, root);

        var scene = EditorSceneManager.GetActiveScene();
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
        AssetDatabase.SaveAssets();
        Debug.Log("[ApartmentDressing] Applied.");
    }

    static void Floors(Transform apartment, Transform root)
    {
        var single = apartment.Find("Floor");
        if (single != null) single.gameObject.SetActive(false);   // replaced by one floor per room

        var group = Child(root, "Floors");
        foreach (var (name, area, color) in Rooms)
        {
            var f = GameObject.CreatePrimitive(PrimitiveType.Cube);
            f.name = $"Floor {name}";
            f.transform.SetParent(group, false);
            f.transform.localPosition = new Vector3(area.center.x, -0.005f, area.center.y);
            f.transform.localScale = new Vector3(area.width, 0.01f, area.height);
            f.GetComponent<Renderer>().sharedMaterial = Material($"Floor{name.Replace(" ", "")}", color, 0.35f);
            Object.DestroyImmediate(f.GetComponent<Collider>());
        }
    }

    static void Rugs(Transform apartment, Transform root)
    {
        var group = Child(root, "Rugs");

        // Living room: rug centered under the coffee table, long side along the table's long side.
        var coffee = FindFurniture(apartment, "Coffee table");
        if (coffee != null)
        {
            var b = Bounds(coffee);
            bool alongX = b.size.x >= b.size.z;
            Rug(group, "rugRectangle", "Living room rug", b.center, alongX ? 0f : 90f, 0.65f);   // ~2.0 x 1.2 m
        }

        // Bedroom: small rug on the open side of the bed (the side facing the room center).
        var bed = FindFurniture(apartment, "Bed");
        if (bed != null)
        {
            var b = Bounds(bed);
            var roomCenter = apartment.TransformPoint(new Vector3(6.5f, 0f, 4.5f));
            bool alongZ = b.size.z >= b.size.x;   // bed runs north-south
            Vector3 c = b.center;
            if (alongZ) c.x += (roomCenter.x < b.center.x ? -1f : 1f) * (b.extents.x + 0.45f);
            else c.z += (roomCenter.z < b.center.z ? -1f : 1f) * (b.extents.z + 0.45f);
            Rug(group, "rugRounded", "Bedroom rug", c, alongZ ? 90f : 0f, 0.45f);               // ~1.4 x 0.8 m
        }
    }

    static void Rug(Transform parent, string model, string label, Vector3 worldCenter, float yaw, float scale)
    {
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>($"{ModelFolder}/{model}.fbx");
        var go = (GameObject)PrefabUtility.InstantiatePrefab(prefab, parent);
        go.name = label;
        go.transform.localScale = Vector3.one * scale;
        go.transform.rotation = Quaternion.Euler(0f, yaw, 0f);
        var b = Bounds(go);
        go.transform.position += new Vector3(worldCenter.x - b.center.x, parent.position.y + 0.001f - b.min.y,
                                             worldCenter.z - b.center.z);
    }

    static void Lights(Transform apartment, Transform root)
    {
        DarkenOutside();
        var group = Child(root, "Lights");
        AddCeilingLights(group);
        AddLampLights(apartment, group);
    }

    static void DarkenOutside()
    {
        // No light from outside: the sun is switched off, the rooms are lit by their own lamps.
        foreach (var l in Object.FindObjectsByType<Light>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            if (l.type == LightType.Directional) l.gameObject.SetActive(false);

        // Without a sun the default sky turns a muddy brown at the horizon: use a plain dark background.
        RenderSettings.skybox = null;
        var cam = Camera.main;
        if (cam != null)
        {
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0.10f, 0.10f, 0.11f);
        }

        // Ambient: a dim, slightly warm fill so corners the lamps miss are not black. Trilight instead of the
        // default skybox, so shadows are not blue.
        RenderSettings.ambientMode = AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = new Color(0.36f, 0.35f, 0.34f);
        RenderSettings.ambientEquatorColor = new Color(0.30f, 0.28f, 0.26f);
        RenderSettings.ambientGroundColor = new Color(0.16f, 0.15f, 0.14f);
    }

    static void AddCeilingLights(Transform group)
    {
        foreach (var (name, area, _) in Rooms)
        {
            var go = new GameObject($"Ceiling light {name}");
            go.transform.SetParent(group, false);
            go.transform.localPosition = new Vector3(area.center.x, CeilingHeight, area.center.y);
            var l = go.AddComponent<Light>();
            l.type = LightType.Point;
            l.color = WarmLight;
            l.range = Mathf.Max(area.width, area.height) * 1.3f;
            l.intensity = 2.4f;
            l.shadows = LightShadows.Soft;
            l.shadowStrength = 0.5f;
        }
    }

    // A warm glow at the shade of every floor lamp (no shadows: small and cheap).
    static void AddLampLights(Transform apartment, Transform group)
    {
        var furniture = apartment.Find("Furniture");
        if (furniture == null) return;
        foreach (Transform t in furniture)
        {
            var src = PrefabUtility.GetCorrespondingObjectFromSource(t.gameObject);
            if (src == null || !src.name.StartsWith("lamp")) continue;
            var b = Bounds(t.gameObject);
            var go = new GameObject($"Lamp light {t.name}");
            go.transform.SetParent(group, true);
            go.transform.position = new Vector3(b.center.x, b.max.y - 0.25f, b.center.z);
            var l = go.AddComponent<Light>();
            l.type = LightType.Point;
            l.color = LampLight;
            l.range = 2.5f;
            l.intensity = 1.2f;
            l.shadows = LightShadows.None;
        }
    }

    static GameObject FindFurniture(Transform apartment, string name)
    {
        var t = apartment.Find($"Furniture/{name}");
        return t != null ? t.gameObject : null;
    }

    static Transform Child(Transform parent, string name)
    {
        var t = new GameObject(name).transform;
        t.SetParent(parent, false);
        return t;
    }

    static Bounds Bounds(GameObject go)
    {
        var rs = go.GetComponentsInChildren<Renderer>();
        var b = rs[0].bounds;
        foreach (var r in rs) b.Encapsulate(r.bounds);
        return b;
    }

    static Material Material(string name, Color color, float smoothness)
    {
        var path = $"Assets/Settings/{name}.mat";
        var m = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m == null)
        {
            m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            AssetDatabase.CreateAsset(m, path);
        }
        m.SetColor("_BaseColor", color);
        m.SetFloat("_Smoothness", smoothness);
        EditorUtility.SetDirty(m);
        return m;
    }
}
