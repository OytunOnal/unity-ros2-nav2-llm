using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Nav;

// Draws the robot's live map (nav_msgs/OccupancyGrid on /map) as a see-through layer on the floor:
// what the robot believes is free (blue) and occupied (red), laid over the real apartment.
// Unknown cells are left transparent, so the mapped area grows as the robot explores.
public class MapOverlay : MonoBehaviour
{
    [SerializeField] string topic = "map";
    [SerializeField] float height = 0.03f;                       // just above floor and rugs
    [SerializeField] Color free = new Color(0.2f, 0.75f, 1f, 0.22f);
    [SerializeField] Color occupied = new Color(1f, 0.3f, 0.2f, 0.9f);

    public int KnownCells { get; private set; }
    public float CellArea { get; private set; }
    public bool HasMap => texture != null;

    Texture2D texture;
    Color32[] pixels;
    MeshFilter meshFilter;

    void Start()
    {
        var go = new GameObject("Map overlay");
        go.transform.SetParent(transform, false);
        meshFilter = go.AddComponent<MeshFilter>();
        go.AddComponent<MeshRenderer>().sharedMaterial = RosToUnity.OverlayMaterial(Color.white);
        ROSConnection.GetOrCreateInstance().Subscribe<OccupancyGridMsg>(topic, OnMap);
    }

    void OnMap(OccupancyGridMsg msg)
    {
        int w = (int)msg.info.width, h = (int)msg.info.height;
        if (w == 0 || h == 0) return;
        if (texture == null || texture.width != w || texture.height != h)
        {
            texture = new Texture2D(w, h, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp };
            pixels = new Color32[w * h];
            meshFilter.GetComponent<MeshRenderer>().sharedMaterial.mainTexture = texture;
        }

        int known = 0;
        Color32 freeC = free, occC = occupied, none = new Color32(0, 0, 0, 0);
        for (int i = 0; i < pixels.Length; i++)
        {
            sbyte v = msg.data[i];                   // row-major from the map origin: index = row * w + col
            if (v < 0) { pixels[i] = none; continue; }
            known++;
            pixels[i] = v >= 65 ? occC : v <= 25 ? freeC : none;
        }
        texture.SetPixels32(pixels);
        texture.Apply(false);
        KnownCells = known;
        CellArea = msg.info.resolution * msg.info.resolution;

        // Quad covering the map, corners converted from ROS (u along map x = columns, v along map y = rows).
        double x0 = msg.info.origin.position.x, y0 = msg.info.origin.position.y;
        double x1 = x0 + w * msg.info.resolution, y1 = y0 + h * msg.info.resolution;
        var mesh = meshFilter.sharedMesh != null ? meshFilter.sharedMesh : new Mesh();
        mesh.vertices = new[]
        {
            RosToUnity.Point(x0, y0, height), RosToUnity.Point(x1, y0, height),
            RosToUnity.Point(x0, y1, height), RosToUnity.Point(x1, y1, height),
        };
        mesh.uv = new[] { new Vector2(0, 0), new Vector2(1, 0), new Vector2(0, 1), new Vector2(1, 1) };
        mesh.triangles = new[] { 0, 1, 2, 2, 1, 3, 0, 2, 1, 2, 3, 1 };   // both sides
        mesh.RecalculateBounds();
        meshFilter.sharedMesh = mesh;
    }
}
