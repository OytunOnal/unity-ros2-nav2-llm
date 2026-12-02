using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;

// Writes every piece of furniture in the apartment to ros2_ws/src/simlab_bringup/config/furniture.json, in
// the ROS map frame, so the robot side can turn "the fridge" into a place to drive to.
//
//   SimLab > Export Furniture for ROS
//
// Positions are in the ROS map frame (RosFrames.cs). Footprints are axis-aligned boxes; "front" is the
// direction the model faces (Kenney models face -Z in their own frame).
public static class FurnitureExporter
{
    const string OutputPath = "ros2_ws/src/simlab_bringup/config/furniture.json";

    // Which room each piece is in, by the apartment's room rectangles (apartment coordinates, see
    // ApartmentBuilder): x 0-5 / 5-8, z 0-3 / 3-6.
    static string RoomAt(Vector3 apartmentPoint)
    {
        bool west = apartmentPoint.x < 5f, south = apartmentPoint.z < 3f;
        if (west) return south ? "kitchen" : "living room";
        return south ? "hallway" : "bedroom";
    }

    [MenuItem("SimLab/Export Furniture for ROS")]
    public static void Export()
    {
        var apartment = GameObject.Find("Apartment");
        var furniture = apartment != null ? apartment.transform.Find("Furniture") : null;
        if (furniture == null) { Debug.LogError("[FurnitureExporter] No Apartment/Furniture in the scene."); return; }

        var items = new List<string>();
        foreach (Transform t in furniture)
        {
            if (!t.gameObject.activeInHierarchy) continue;
            var renderers = t.GetComponentsInChildren<Renderer>();
            if (renderers.Length == 0) continue;
            var b = renderers[0].bounds;
            foreach (var r in renderers) b.Encapsulate(r.bounds);

            Vector2 a = UnityToRos.Point(b.min), c = UnityToRos.Point(b.max);
            float minX = Mathf.Min(a.x, c.x), maxX = Mathf.Max(a.x, c.x);
            float minY = Mathf.Min(a.y, c.y), maxY = Mathf.Max(a.y, c.y);
            float frontYaw = UnityToRos.Yaw(t.rotation * Vector3.back);   // models face their local -Z
            string room = RoomAt(apartment.transform.InverseTransformPoint(b.center));
            var src = PrefabUtility.GetCorrespondingObjectFromSource(t.gameObject);
            bool solid = t.GetComponentInChildren<Collider>() != null;

            items.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "    {{\"name\": \"{0}\", \"model\": \"{1}\", \"room\": \"{2}\", \"solid\": {3}, " +
                "\"min\": [{4:F3}, {5:F3}], \"max\": [{6:F3}, {7:F3}], \"height\": {8:F3}, \"front_yaw\": {9:F3}",
                t.name, src != null ? src.name : "", room, solid ? "true" : "false",
                minX, minY, maxX, maxY, b.size.y, frontYaw) + "}");   // "}}" next to a format item breaks parsing
        }

        var json = new StringBuilder();
        json.Append("{\n  \"frame\": \"map\",\n  \"note\": \"Exported from Unity by SimLab > Export Furniture for ROS. Axis-aligned footprints in meters.\",\n  \"furniture\": [\n");
        json.Append(string.Join(",\n", items));
        json.Append("\n  ]\n}\n");

        var path = Path.GetFullPath(Path.Combine(Application.dataPath, "..", OutputPath));
        File.WriteAllText(path, json.ToString());
        Debug.Log($"[FurnitureExporter] Wrote {items.Count} items to {path}");
    }
}
