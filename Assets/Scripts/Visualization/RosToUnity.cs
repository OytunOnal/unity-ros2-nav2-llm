using UnityEngine;

// ROS map coordinates -> Unity world. The robot starts at the Unity origin facing +Z, and SLAM puts the
// map frame where the robot starts, so the two frames line up (up to SLAM drift).
// ROS: x forward, y left, z up. Unity: z forward, x right, y up.
public static class RosToUnity
{
    public static Vector3 Point(double x, double y, double z = 0) => new Vector3(-(float)y, (float)z, (float)x);

    public static Material OverlayMaterial(Color color)
    {
        // Sprites/Default: unlit, transparent, vertex colors; available in URP without extra setup.
        var m = new Material(Shader.Find("Sprites/Default")) { color = color };
        m.renderQueue = 3100;
        return m;
    }
}
