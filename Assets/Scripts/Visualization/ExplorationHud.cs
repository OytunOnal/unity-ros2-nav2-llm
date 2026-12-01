using UnityEngine;

// Small status panel in the top-right corner of the Game view: how much of the apartment the robot has
// mapped, how many frontiers are left, and where it is heading. Fed by MapOverlay and ExplorationOverlay.
public class ExplorationHud : MonoBehaviour
{
    [SerializeField] MapOverlay map;
    [SerializeField] ExplorationOverlay exploration;
    [SerializeField] float floorArea = 48f;   // the apartment is 8 x 6 m

    GUIStyle box, title, line;
    float startTime;

    void Start()
    {
        if (map == null) map = FindFirstObjectByType<MapOverlay>();
        if (exploration == null) exploration = FindFirstObjectByType<ExplorationOverlay>();
        startTime = Time.time;
    }

    void OnGUI()
    {
        if (box == null)
        {
            box = new GUIStyle(GUI.skin.box) { padding = new RectOffset(12, 12, 10, 10) };
            box.normal.background = MakeTex(new Color(0.05f, 0.06f, 0.08f, 0.78f));
            title = new GUIStyle(GUI.skin.label) { fontSize = 15, fontStyle = FontStyle.Bold };
            title.normal.textColor = Color.white;
            line = new GUIStyle(GUI.skin.label) { fontSize = 13 };
            line.normal.textColor = new Color(0.85f, 0.9f, 0.95f);
        }

        const float w = 250f;
        GUILayout.BeginArea(new Rect(Screen.width - w - 12f, 12f, w, 140f), box);
        GUILayout.Label("Robot's map", title);
        if (map == null || !map.HasMap)
        {
            GUILayout.Label("waiting for /map ...", line);
        }
        else
        {
            float known = map.KnownCells * map.CellArea;
            GUILayout.Label($"Known area: {known:F1} m²  ({Mathf.Clamp01(known / floorArea) * 100f:F0}% of floor)", line);
            if (exploration != null)
            {
                GUILayout.Label($"Frontier cells: {exploration.FrontierCells}", line);
                GUILayout.Label(exploration.Goal.HasValue ? "Heading to the orange ball" :
                                exploration.FrontierCells == 0 ? "Exploration finished" : "Choosing a frontier", line);
            }
            GUILayout.Label($"Time: {Time.time - startTime:F0} s", line);
        }
        GUILayout.EndArea();
    }

    static Texture2D MakeTex(Color c)
    {
        var t = new Texture2D(1, 1);
        t.SetPixel(0, 0, c);
        t.Apply();
        return t;
    }
}
