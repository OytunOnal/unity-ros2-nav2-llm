using System;
using RosMessageTypes.BuiltinInterfaces;

// One place that decides which clock Unity stamps ROS messages with. Every publisher uses it, so all
// stamps agree (TF lookups fail when sensor data and transforms use different clocks).
// Today: wall-clock time, the clock ROS nodes in WSL use by default.
// Later (Nav2): simulation time published on /clock, with use_sim_time:=true on the ROS side.
public static class RosTime
{
    public static TimeMsg Now()
    {
        long ticks = (DateTime.UtcNow - DateTime.UnixEpoch).Ticks;
        int sec = (int)(ticks / TimeSpan.TicksPerSecond);
        uint nanosec = (uint)((ticks % TimeSpan.TicksPerSecond) * 100); // 1 tick = 100 ns
        return new TimeMsg(sec, nanosec);
    }
}
