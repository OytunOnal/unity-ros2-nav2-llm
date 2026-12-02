using System;
using RosMessageTypes.Geometry;
using UnityEngine;

// The one place that converts between Unity's world and the ROS map frame. The robot starts at the Unity
// origin facing +Z, and SLAM puts the map frame where the robot starts, so the two frames line up.
// ROS: x forward, y left, z up, yaw counter-clockwise from +x. Unity: z forward, x right, y up.

public static class RosToUnity
{
    public static Vector3 Point(double x, double y, double z = 0) => new Vector3(-(float)y, (float)z, (float)x);
}

public static class UnityToRos
{
    // Map-frame (x, y) of a Unity position; its height is dropped.
    public static Vector2 Point(Vector3 p) => new Vector2(p.z, -p.x);

    // Map-frame heading of a Unity direction (for example transform.forward).
    public static float Yaw(Vector3 direction) => Mathf.Atan2(-direction.x, direction.z);

    // A rotation about the ROS z axis only, as a ROS quaternion.
    public static QuaternionMsg YawToQuaternion(double yaw) =>
        new QuaternionMsg(0.0, 0.0, Math.Sin(yaw / 2.0), Math.Cos(yaw / 2.0));
}
