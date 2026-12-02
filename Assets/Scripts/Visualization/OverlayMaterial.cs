using UnityEngine;

// The material every ROS overlay (map, frontiers, plan, goal) is drawn with.
public static class OverlayMaterial
{
    public static Material Create(Color color)
    {
        // Sprites/Default: unlit, transparent, vertex colors; available in URP without extra setup.
        var m = new Material(Shader.Find("Sprites/Default")) { color = color };
        m.renderQueue = 3100;
        return m;
    }
}
