using System;
using System.Collections.Generic;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using Object = UnityEngine.Object;

// Keeps the Console readable while the ROS side is down or starting. ROS-TCP-Connector logs an error for
// every reconnect attempt ("ROS Connection to ... failed", about once a second), and the endpoint reports
// "Not registered to publish topic" for the first few messages of each topic while it starts. Both are
// expected, not faults. This shows one warning when the bridge becomes unreachable, one line when it is
// back, and each startup race once per topic as a warning. Every other message passes through unchanged.
public class RosLogFilter : MonoBehaviour
{
    class Handler : ILogHandler
    {
        public readonly ILogHandler inner;
        public readonly object gate = new object();
        public bool reportedDown;                         // a "bridge unreachable" warning is showing
        readonly HashSet<string> notRegistered = new HashSet<string>();

        public Handler(ILogHandler inner) { this.inner = inner; }

        public void LogFormat(LogType type, Object context, string format, params object[] args)
        {
            string text = args != null && args.Length > 0 ? string.Format(format, args) : format;
            if (type == LogType.Error && text.StartsWith("ROS Connection to ", StringComparison.Ordinal))
            {
                lock (gate)
                {
                    if (reportedDown) return;
                    reportedDown = true;
                }
                int dash = text.IndexOf(" failed", StringComparison.Ordinal);
                string where = dash > 0 ? text.Substring(0, dash) : "ROS Connection";
                inner.LogFormat(LogType.Warning, context, "{0} not reachable; retrying quietly. " +
                    "Start the bridge in WSL: ros2 launch simlab_bringup sim_bridge.launch.py", where);
                return;
            }
            if (type == LogType.Error && text.StartsWith("Not registered to publish topic", StringComparison.Ordinal))
            {
                int q0 = text.IndexOf('\''), q1 = q0 >= 0 ? text.IndexOf('\'', q0 + 1) : -1;
                string topic = q1 > q0 ? text.Substring(q0 + 1, q1 - q0 - 1) : text;
                lock (gate)
                {
                    if (!notRegistered.Add(topic)) return;
                }
                inner.LogFormat(LogType.Warning, context, "ROS endpoint not ready for '{0}' yet (startup race, " +
                    "harmless; shown once per topic)", topic);
                return;
            }
            inner.LogFormat(type, context, format, args);
        }

        public void LogException(Exception exception, Object context) => inner.LogException(exception, context);
    }

    static Handler handler;
    ROSConnection ros;
    bool wasConnected;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Install()
    {
        if (!(Debug.unityLogger.logHandler is Handler))
        {
            handler = new Handler(Debug.unityLogger.logHandler);
            Debug.unityLogger.logHandler = handler;
        }
        var go = new GameObject("ROS log filter") { hideFlags = HideFlags.HideAndDontSave };
        DontDestroyOnLoad(go);
        go.AddComponent<RosLogFilter>();
    }

    void Update()
    {
        if (ros == null) ros = ROSConnection.GetOrCreateInstance();
        bool connected = ros.HasConnectionThread && !ros.HasConnectionError;
        if (connected && !wasConnected)
        {
            bool wasDown;
            lock (handler.gate) { wasDown = handler.reportedDown; handler.reportedDown = false; }
            if (wasDown) Debug.Log("ROS bridge connected.");
        }
        wasConnected = connected;
    }

    void OnApplicationQuit()
    {
        if (handler != null && Debug.unityLogger.logHandler == handler)
            Debug.unityLogger.logHandler = handler.inner;
    }
}
