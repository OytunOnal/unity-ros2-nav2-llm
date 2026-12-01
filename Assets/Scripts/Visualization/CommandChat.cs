using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

// Chat panel in the bottom-left corner of the Game view: type a command, the robot answers.
// Sends std_msgs/String on agent/command and std_msgs/Empty on agent/cancel; shows the JSON updates the
// agent node (ros2 run simlab_agent serve) publishes on agent/status. Commands sent from elsewhere
// (for example `ros2 topic pub` in a terminal) show up here too.
public class CommandChat : MonoBehaviour
{
    [SerializeField] string commandTopic = "agent/command";
    [SerializeField] string cancelTopic = "agent/cancel";
    [SerializeField] string statusTopic = "agent/status";
    [SerializeField] int maxEntries = 6;

    // One agent/status message. Fields missing from the JSON keep these defaults.
    [System.Serializable]
    class Status
    {
        public int id = -1;
        public string stage = "", command = "", place = "", reason = "", status = "";
        public float llm_s = -1f, remaining_m = -1f, drive_s = -1f;
    }

    class Entry
    {
        public int id = -1;              // -1 until the agent confirms it got the command
        public string user;
        public string robot = "sending ...";
        public Color color = Waiting;
    }

    static readonly Color Waiting = new Color(0.75f, 0.8f, 0.85f);
    static readonly Color Busy = new Color(1f, 0.82f, 0.35f);
    static readonly Color Good = new Color(0.45f, 0.95f, 0.6f);
    static readonly Color Bad = new Color(1f, 0.5f, 0.45f);

    ROSConnection ros;
    readonly List<Entry> entries = new List<Entry>();
    string input = "";
    bool focusInput = true;
    GUIStyle box, title, userLine, robotLine, field, button;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(commandTopic);
        ros.RegisterPublisher<EmptyMsg>(cancelTopic);
        ros.Subscribe<StringMsg>(statusTopic, OnStatus);
    }

    void Send()
    {
        string text = input.Trim();
        if (text.Length == 0) return;
        entries.Add(new Entry { user = text });
        Trim();
        ros.Publish(commandTopic, new StringMsg(text));
        input = "";
        focusInput = true;
    }

    void OnStatus(StringMsg msg)
    {
        Status s;
        try { s = JsonUtility.FromJson<Status>(msg.data); }
        catch (System.ArgumentException) { return; }

        Entry e = entries.Find(x => x.id == s.id && s.id >= 0);
        if (e == null && s.stage == "thinking")
        {
            // Our own command coming back from the agent, or one sent from another tool.
            e = entries.Find(x => x.id < 0 && x.user == s.command);
            if (e == null) { e = new Entry { user = s.command }; entries.Add(e); Trim(); }
            e.id = s.id;
        }
        if (e == null) return;
        Describe(e, s);
    }

    static void Describe(Entry e, Status s)
    {
        string why = string.IsNullOrEmpty(s.reason) ? "" : $" ({s.reason})";
        switch (s.stage)
        {
            case "thinking":
                e.robot = "thinking ..."; e.color = Busy; break;
            case "driving":
                e.robot = $"going to {Pretty(s.place)}{why}" +
                          (s.remaining_m >= 0 ? $", {s.remaining_m:F1} m left" : "");
                e.color = Busy; break;
            case "done":
                switch (s.status)
                {
                    case "succeeded": e.robot = $"arrived at {Pretty(s.place)} in {s.drive_s:F0} s"; e.color = Good; break;
                    case "no_place": e.robot = $"I don't know where that is{why}"; e.color = Bad; break;
                    case "canceled": e.robot = "stopped"; e.color = Waiting; break;
                    case "aborted": e.robot = $"could not reach {Pretty(s.place)}"; e.color = Bad; break;
                    case "nav2_unavailable": e.robot = "Nav2 is not running"; e.color = Bad; break;
                    case "llm_error": e.robot = $"the language model did not answer{why}"; e.color = Bad; break;
                    default: e.robot = s.status; e.color = Bad; break;
                }
                break;
        }
    }

    static string Pretty(string place) => string.IsNullOrEmpty(place) ? "?" : place.Replace('_', ' ');

    void Trim()
    {
        while (entries.Count > maxEntries) entries.RemoveAt(0);
    }

    void OnGUI()
    {
        if (box == null) MakeStyles();

        const float w = 440f, lineH = 20f;
        float h = 74f + entries.Count * (2 * lineH + 6f);
        var area = new Rect(12f, Screen.height - h - 12f, w, h);

        // Enter sends; checked before the text field sees the key.
        Event ev = Event.current;
        if (ev.type == EventType.KeyDown && (ev.keyCode == KeyCode.Return || ev.keyCode == KeyCode.KeypadEnter)
            && GUI.GetNameOfFocusedControl() == "command")
        {
            Send();
            ev.Use();
        }

        GUILayout.BeginArea(area, box);
        GUILayout.Label("Talk to the robot", title);
        foreach (Entry e in entries)
        {
            GUILayout.Label("you:  " + e.user, userLine, GUILayout.Height(lineH));
            robotLine.normal.textColor = e.color;
            GUILayout.Label("robot: " + e.robot, robotLine, GUILayout.Height(lineH));
            GUILayout.Space(6f);
        }
        GUILayout.BeginHorizontal();
        GUI.SetNextControlName("command");
        input = GUILayout.TextField(input, 120, field, GUILayout.Height(26f));
        if (GUILayout.Button("Send", button, GUILayout.Width(56f), GUILayout.Height(26f))) Send();
        if (GUILayout.Button("Stop", button, GUILayout.Width(56f), GUILayout.Height(26f)))
            ros.Publish(cancelTopic, new EmptyMsg());
        GUILayout.EndHorizontal();
        GUILayout.EndArea();

        if (focusInput && ev.type == EventType.Repaint)
        {
            GUI.FocusControl("command");
            focusInput = false;
        }
    }

    void MakeStyles()
    {
        box = new GUIStyle(GUI.skin.box) { padding = new RectOffset(12, 12, 10, 10) };
        box.normal.background = MakeTex(new Color(0.05f, 0.06f, 0.08f, 0.82f));
        title = new GUIStyle(GUI.skin.label) { fontSize = 15, fontStyle = FontStyle.Bold };
        title.normal.textColor = Color.white;
        userLine = new GUIStyle(GUI.skin.label) { fontSize = 14 };
        userLine.normal.textColor = Color.white;
        robotLine = new GUIStyle(GUI.skin.label) { fontSize = 14 };
        field = new GUIStyle(GUI.skin.textField) { fontSize = 14, alignment = TextAnchor.MiddleLeft };
        button = new GUIStyle(GUI.skin.button) { fontSize = 13 };
    }

    static Texture2D MakeTex(Color c)
    {
        var t = new Texture2D(1, 1);
        t.SetPixel(0, 0, c);
        t.Apply();
        return t;
    }
}
