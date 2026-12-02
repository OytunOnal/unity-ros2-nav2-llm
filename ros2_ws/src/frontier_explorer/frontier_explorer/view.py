"""
What the explorer shows: frontiers and its current goal.

Published twice: as visualization_msgs/MarkerArray for rviz2, and as plain geometry_msgs/PoseArray
copies for clients that cannot read the ROS 2 Marker message (for example older Unity
ROS-TCP-Connector message definitions).
"""
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class ExplorerView:

    def __init__(self, node: Node, frame: str):
        self.node = node
        self.frame = frame
        self.markers = node.create_publisher(MarkerArray, 'explore/frontiers', 10)
        self.cells = node.create_publisher(PoseArray, 'explore/frontier_cells', 10)
        self.goal = node.create_publisher(PoseArray, 'explore/goal', 10)

    def publish(self, frontier_points: list, cell_size: float, goal=None):
        """`frontier_points`: one list of (x, y) per frontier. `goal`: (x, y) or None."""
        self.markers.publish(self.marker_array(frontier_points, cell_size, goal))
        stamp = self.node.get_clock().now().to_msg()
        self.cells.publish(self.pose_array([p for f in frontier_points for p in f], stamp))
        self.goal.publish(self.pose_array([goal] if goal is not None else [], stamp))

    def marker_array(self, frontier_points: list, cell_size: float, goal) -> MarkerArray:
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers = [clear]
        for i, points in enumerate(frontier_points):
            m = self.marker('frontiers', Marker.POINTS, (0.1, 0.8, 1.0, 0.9))
            m.id = i
            m.scale.x = m.scale.y = cell_size
            m.points = [Point(x=x, y=y, z=0.02) for x, y in points]
            markers.append(m)
        if goal is not None:
            g = self.marker('goal', Marker.SPHERE, (1.0, 0.6, 0.0, 1.0))
            g.pose.position.x, g.pose.position.y = goal
            g.pose.orientation.w = 1.0
            g.scale.x = g.scale.y = g.scale.z = 0.2
            markers.append(g)
        return MarkerArray(markers=markers)

    def marker(self, namespace: str, kind: int, rgba: tuple) -> Marker:
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.type = namespace, kind
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def pose_array(self, points: list, stamp) -> PoseArray:
        array = PoseArray()
        array.header.frame_id = self.frame
        array.header.stamp = stamp
        for x, y in points:
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.w = 1.0
            array.poses.append(pose)
        return array
