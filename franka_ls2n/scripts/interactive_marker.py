#!/usr/bin/env python3

# This is the first version of the marker node ( still needs to be updated).


import sys

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from interactive_markers import InteractiveMarkerServer
from interactive_markers import MenuHandler
import rclpy
from tf2_ros.transform_broadcaster import TransformBroadcaster
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import InteractiveMarker
from visualization_msgs.msg import InteractiveMarkerControl
from visualization_msgs.msg import InteractiveMarkerFeedback
from visualization_msgs.msg import Marker



node = None
server = None
menu_handler = MenuHandler()
br = None
counter = 0
marker_pose = PoseStamped()
publisher = None


def pub_Pose():
    global node, marker_pose, publisher
    time = node.get_clock().now()
    marker_pose.header.stamp = time.to_msg()
    marker_pose.header.frame_id = 'franka'
    publisher.publish(marker_pose)


def processFeedback(feedback):
    global marker_pose
    log_prefix = (
        f"Feedback from marker '{feedback.marker_name}' / control '{feedback.control_name}'"
    )

    log_mouse = ''
    if feedback.mouse_point_valid:
        log_mouse = (
            f'{feedback.mouse_point.x}, {feedback.mouse_point.y}, '
            f'{feedback.mouse_point.z} in frame {feedback.header.frame_id}'
        )
    marker_pose.pose=feedback.pose


def makeBox(msg):
    marker = Marker()

    marker.type = Marker.CUBE
    marker.scale.x = msg.scale * 0.45
    marker.scale.y = msg.scale * 0.45
    marker.scale.z = msg.scale * 0.45
    marker.color.r = 0.5
    marker.color.g = 0.5
    marker.color.b = 0.5
    marker.color.a = 1.0
    return marker


def makeBoxControl(msg):
    control = InteractiveMarkerControl()
    control.always_visible = True
    control.markers.append(makeBox(msg))
    msg.controls.append(control)
    return control


def saveMarker(int_marker):
    server.insert(int_marker, feedback_callback=processFeedback)


def normalizeQuaternion(quaternion_msg):
    norm = quaternion_msg.x**2 + quaternion_msg.y**2 + quaternion_msg.z**2 + quaternion_msg.w**2
    s = norm**(-0.5)
    quaternion_msg.x *= s
    quaternion_msg.y *= s
    quaternion_msg.z *= s
    quaternion_msg.w *= s





def wait_for_initial_pose(tcp_frame):
    global node

    tf_buffer = Buffer()
    _tf_listener = TransformListener(tf_buffer, node)  

    marker = PoseStamped()
    marker.pose.orientation.w = 1.0

    deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=10.0)
    while rclpy.ok() and node.get_clock().now() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = tf_buffer.lookup_transform('world', tcp_frame, rclpy.time.Time())
            t = tf.transform.translation
            r = tf.transform.rotation
            marker.pose.position.x = t.x
            marker.pose.position.y = t.y
            marker.pose.position.z = t.z
            marker.pose.orientation.x = r.x
            marker.pose.orientation.y = r.y
            marker.pose.orientation.z = r.z
            marker.pose.orientation.w = r.w
            node.get_logger().info(
                f'Spawning marker at TCP frame "{tcp_frame}": '
                f'({t.x:.3f}, {t.y:.3f}, {t.z:.3f})'
            )
            return marker
        except Exception:
            pass

    node.get_logger().warn(
        f'Could not look up TCP frame "{tcp_frame}" within 10 s — spawning at origin'
    )
    return marker


def make6DofMarker(fixed, interaction_mode, marker_pose, scale, show_6dof=False):
    int_marker = InteractiveMarker()
    int_marker.header.frame_id = 'world'
    int_marker.pose= marker_pose.pose
    int_marker.scale = scale

    int_marker.name = 'franka_TCP'
    int_marker.description = 'franka_TCP'

    # insert a box
    #makeBoxControl(int_marker)
    #int_marker.controls[0].interaction_mode = interaction_mode

    if fixed:
        int_marker.name += '_fixed'
        int_marker.description += '\n(fixed orientation)'

    if interaction_mode != InteractiveMarkerControl.NONE:
        control_modes_dict = {
            InteractiveMarkerControl.MOVE_3D: 'MOVE_3D',
            InteractiveMarkerControl.ROTATE_3D: 'ROTATE_3D',
            InteractiveMarkerControl.MOVE_ROTATE_3D: 'MOVE_ROTATE_3D'
        }
        int_marker.name += '_' + control_modes_dict[interaction_mode]
        int_marker.description = '3D Control'
        if show_6dof:
            int_marker.description += ' franka_TCP'
        int_marker.description += '\n' + control_modes_dict[interaction_mode]

    if show_6dof:
        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 1.0
        control.orientation.y = 0.0
        control.orientation.z = 0.0
        normalizeQuaternion(control.orientation)
        control.name = 'rotate_x'
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 1.0
        control.orientation.y = 0.0
        control.orientation.z = 0.0
        normalizeQuaternion(control.orientation)
        control.name = 'move_x'
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 0.0
        control.orientation.y = 1.0
        control.orientation.z = 0.0
        normalizeQuaternion(control.orientation)
        control.name = 'rotate_z'
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 0.0
        control.orientation.y = 1.0
        control.orientation.z = 0.0
        normalizeQuaternion(control.orientation)
        control.name = 'move_z'
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 0.0
        control.orientation.y = 0.0
        control.orientation.z = 1.0
        normalizeQuaternion(control.orientation)
        control.name = 'rotate_y'
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

        control = InteractiveMarkerControl()
        control.orientation.w = 1.0
        control.orientation.x = 0.0
        control.orientation.y = 0.0
        control.orientation.z = 1.0
        normalizeQuaternion(control.orientation)
        control.name = 'move_y'
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        if fixed:
            control.orientation_mode = InteractiveMarkerControl.FIXED
        int_marker.controls.append(control)

    server.insert(int_marker, feedback_callback=processFeedback)
    menu_handler.apply(server, int_marker.name)
    


if __name__ == '__main__':
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('franka_pose')
    br = TransformBroadcaster(node)
    publisher = node.create_publisher(PoseStamped, '/franka/pose', 10)

    server = InteractiveMarkerServer(node, 'franka_pose')

    menu_handler.insert('First Entry', callback=processFeedback)
    menu_handler.insert('Second Entry', callback=processFeedback)
    sub_menu_handle = menu_handler.insert('Submenu')
    menu_handler.insert('First Entry', parent=sub_menu_handle, callback=processFeedback)
    menu_handler.insert('Second Entry', parent=sub_menu_handle, callback=processFeedback)

    node.declare_parameter('tool_xyz', '0 0 0')
    tool_xyz= node.get_parameter('tool_xyz').value
    node.declare_parameter('tool_rpy', '0 0 0')
    tool_rpy= node.get_parameter('tool_rpy').value
    tool_xyz = tool_xyz.split()
    tool_rpy = tool_rpy.split()

    node.declare_parameter('tcp_frame', 'fr3_link8')
    tcp_frame = node.get_parameter('tcp_frame').value

    marker_pose = PoseStamped()
    marker_pose = wait_for_initial_pose(tcp_frame)
    scale = 0.1

    test= make6DofMarker(False, InteractiveMarkerControl.NONE, marker_pose,scale, True)
    #make6DofMarker(False, InteractiveMarkerControl.MOVE_ROTATE_3D, marker_pose,scale, True)

    timer = node.create_timer(0.01, pub_Pose)
    
    server.applyChanges()

    rclpy.spin(node)
    server.shutdown()
