using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UIElements;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

// Chat panel down the right side of the Game view (UI Toolkit: Assets/UI/Chat/CommandChat.uxml + .uss).
// Sends std_msgs/String on agent/command and std_msgs/Empty on agent/cancel; shows the JSON updates the
// agent node (ros2 run simlab_agent serve) publishes on agent/status. Commands sent from elsewhere
// (for example `ros2 topic pub` in a terminal) show up here too.
[RequireComponent(typeof(UIDocument))]
public class CommandChat : MonoBehaviour
{
    [SerializeField] string commandTopic = "agent/command";
    [SerializeField] string cancelTopic = "agent/cancel";
    [SerializeField] string statusTopic = "agent/status";
    [SerializeField] int maxEntries = 30;
    [SerializeField, Range(0.2f, 0.45f)] float panelFraction = 0.3f;   // must match .chat-panel width in USS
    [SerializeField] float fitWidth = 8.6f;                            // meters of floor to keep visible
    [SerializeField] Camera view;

    // One agent/status message. The protocol, including every status name used below, is documented once,
    // in ros2_ws/src/simlab_agent/simlab_agent/server.py. Fields missing from the JSON keep these defaults.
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
        public VisualElement robotBubble;
        public Label robotText, robotDetail;
    }

    const string Busy = "robot-bubble--busy", Good = "robot-bubble--good", Bad = "robot-bubble--bad";

    ROSConnection ros;
    readonly List<Entry> entries = new List<Entry>();
    ScrollView list;
    TextField field;
    Label hint, connection;
    VisualElement dot;
    float baseSize;
    bool warnedBadStatus;

    void OnEnable()
    {
        VisualElement root = GetComponent<UIDocument>().rootVisualElement;
        list = root.Q<ScrollView>("messageList");
        field = root.Q<TextField>("commandField");
        hint = root.Q<Label>("hintLabel");
        connection = root.Q<Label>("modelLabel");
        dot = root.Q("statusDot");
        root.Q<Button>("sendButton").clicked += Send;
        root.Q<Button>("stopButton").clicked += () => ros?.Publish(cancelTopic, new EmptyMsg());
        // Enter sends. TrickleDown so the field does not swallow the key first.
        field.RegisterCallback<KeyDownEvent>(e =>
        {
            if (e.keyCode == KeyCode.Return || e.keyCode == KeyCode.KeypadEnter)
            {
                Send();
                e.StopPropagation();
            }
        }, TrickleDown.TrickleDown);
    }

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(commandTopic);
        ros.RegisterPublisher<EmptyMsg>(cancelTopic);
        ros.Subscribe<StringMsg>(statusTopic, OnStatus);
        if (view == null) view = Camera.main;
        if (view != null) baseSize = view.orthographicSize;
        field.Focus();
    }

    void Send()
    {
        string text = field.value.Trim();
        field.value = "";
        field.Focus();
        if (text.Length == 0 || ros == null) return;
        AddEntry(text);
        ros.Publish(commandTopic, new StringMsg(text));
    }

    Entry AddEntry(string text)
    {
        hint.style.display = DisplayStyle.None;
        var user = new VisualElement();
        user.AddToClassList("user-bubble");
        var userText = new Label(text);
        userText.AddToClassList("user-text");
        user.Add(userText);

        var e = new Entry { user = text, robotBubble = new VisualElement() };
        e.robotBubble.AddToClassList("robot-bubble");
        e.robotText = new Label("sending ...");
        e.robotText.AddToClassList("robot-text");
        e.robotDetail = new Label();
        e.robotDetail.AddToClassList("robot-detail");
        e.robotDetail.style.display = DisplayStyle.None;
        e.robotBubble.Add(e.robotText);
        e.robotBubble.Add(e.robotDetail);

        list.Add(user);
        list.Add(e.robotBubble);
        entries.Add(e);
        while (entries.Count > maxEntries)
        {
            list.RemoveAt(1);               // index 0 is the hint label
            list.RemoveAt(1);
            entries.RemoveAt(0);
        }
        ScrollToEnd();
        return e;
    }

    void OnStatus(StringMsg msg)
    {
        Status s;
        try { s = JsonUtility.FromJson<Status>(msg.data); }
        catch (System.ArgumentException error)
        {
            if (!warnedBadStatus) Debug.LogWarning($"CommandChat: unreadable agent/status message ({error.Message}): {msg.data}");
            warnedBadStatus = true;
            return;
        }

        Entry e = s.id >= 0 ? entries.Find(x => x.id == s.id) : null;
        if (e == null && s.stage == "thinking")
        {
            // Our own command coming back from the agent, or one sent from another tool.
            e = entries.Find(x => x.id < 0 && x.user == s.command) ?? AddEntry(s.command);
            e.id = s.id;
        }
        if (e == null) return;
        Describe(e, s);
        ScrollToEnd();
    }

    static void Describe(Entry e, Status s)
    {
        string text = s.status, state = Bad;
        switch (s.stage)
        {
            case "thinking":
                text = "thinking ..."; state = Busy; break;
            case "driving":
                text = $"Going to the {Pretty(s.place)}" + (s.remaining_m >= 0 ? $", {s.remaining_m:F1} m left" : "");
                state = Busy; break;
            case "done":
                switch (s.status)
                {
                    case "succeeded": text = $"Arrived at the {Pretty(s.place)} in {s.drive_s:F0} s"; state = Good; break;
                    case "no_place": text = "I don't know where that is."; break;
                    case "canceled": text = "Stopped."; state = ""; break;
                    case "aborted": text = $"I could not reach the {Pretty(s.place)}."; break;
                    case "nav2_unavailable": text = "Navigation is not running."; break;
                    case "llm_error": text = "The language model did not answer."; break;
                }
                break;
        }
        e.robotText.text = text;
        e.robotBubble.RemoveFromClassList(Busy);
        e.robotBubble.RemoveFromClassList(Good);
        e.robotBubble.RemoveFromClassList(Bad);
        if (state.Length > 0) e.robotBubble.AddToClassList(state);

        string detail = s.reason;
        if (s.llm_s >= 0) detail += (detail.Length > 0 ? "  ·  " : "") + $"understood in {s.llm_s:F1} s";
        e.robotDetail.text = detail;
        e.robotDetail.style.display = detail.Length > 0 ? DisplayStyle.Flex : DisplayStyle.None;
    }

    static string Pretty(string place) =>
        string.IsNullOrEmpty(place) ? "?" : place == "tv" ? "TV" : place.Replace('_', ' ');

    void ScrollToEnd()
    {
        // Wait one layout pass so the new bubbles have a height.
        list.schedule.Execute(() => list.scrollOffset = new Vector2(0f, float.MaxValue));
    }

    // Keep the apartment out from under the panel: draw the camera only in the free part of the screen,
    // zoomed out if needed so the whole floor still fits across. Also show the bridge connection state.
    void LateUpdate()
    {
        if (view != null)
        {
            view.rect = new Rect(0f, 0f, 1f - panelFraction, 1f);
            view.orthographicSize = Mathf.Max(baseSize, fitWidth / (2f * view.aspect));
        }
        bool online = ros != null && ros.HasConnectionThread && !ros.HasConnectionError;
        dot.EnableInClassList("status-dot--online", online);
        connection.text = online ? "connected" : "offline";
    }
}
