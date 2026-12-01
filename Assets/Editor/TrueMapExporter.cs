using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;

// Writes the apartment's true occupancy at the lidar's height as a ROS map (PGM + YAML) in the map frame,
// straight from the scene's colliders. It is not for navigation: the robot uses the map it built itself with
// SLAM. It is the reference to measure that map against (eval/compare_map.py).
// Map frame: SLAM put it where the robot started, the Unity origin facing +Z, so map x = Unity z and
// map y = -Unity x (same convention as SimLab > Export Furniture for ROS).
public static class TrueMapExporter
{
    const float Resolution = 0.01f;           // m per cell; finer than the 5 cm SLAM map on purpose
    const float LidarHeight = 0.142f;         // base_scan above the floor (URDF)
    const float SlabHalfHeight = 0.004f;      // the scan plane, a few mm thick
    static readonly Vector2 MapMin = new Vector2(-2.0f, -2.0f);   // map frame, m
    static readonly Vector2 MapMax = new Vector2(5.0f, 7.0f);

    [MenuItem("SimLab/Export True Map (lidar height)")]
    public static void Export()
    {
        string dir = Path.Combine(Application.dataPath, "..", "ros2_ws", "src", "simlab_bringup", "maps");
        Export(Path.Combine(dir, "apartment_truth"));
    }

    public static string Export(string basePath)
    {
        int w = Mathf.RoundToInt((MapMax.x - MapMin.x) / Resolution);
        int h = Mathf.RoundToInt((MapMax.y - MapMin.y) / Resolution);
        var pixels = new byte[w * h];
        var half = new Vector3(Resolution / 2f, SlabHalfHeight, Resolution / 2f);
        var hits = new Collider[8];
        int occupied = 0;
        for (int row = 0; row < h; row++)
        {
            float my = MapMax.y - (row + 0.5f) * Resolution;     // PGM row 0 is the top (largest y)
            for (int col = 0; col < w; col++)
            {
                float mx = MapMin.x + (col + 0.5f) * Resolution;
                var center = new Vector3(-my, LidarHeight, mx);  // map (x, y) -> Unity (-y, h, x)
                int n = Physics.OverlapBoxNonAlloc(center, half, hits, Quaternion.identity, ~0, QueryTriggerInteraction.Ignore);
                bool solid = false;
                for (int i = 0; i < n && !solid; i++)
                    solid = hits[i].attachedArticulationBody == null;   // ignore the robot itself
                pixels[row * w + col] = solid ? (byte)0 : (byte)254;
                if (solid) occupied++;
            }
        }

        using (var f = new FileStream(basePath + ".pgm", FileMode.Create))
        {
            byte[] header = Encoding.ASCII.GetBytes($"P5\n{w} {h}\n255\n");
            f.Write(header, 0, header.Length);
            f.Write(pixels, 0, pixels.Length);
        }
        File.WriteAllText(basePath + ".yaml",
            $"image: {Path.GetFileName(basePath)}.pgm\nmode: trinary\nresolution: {Resolution}\n" +
            $"origin: [{MapMin.x}, {MapMin.y}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
        string msg = $"True map {w}x{h} cells at {Resolution} m, {occupied} occupied -> {basePath}.pgm";
        Debug.Log(msg);
        return msg;
    }
}
