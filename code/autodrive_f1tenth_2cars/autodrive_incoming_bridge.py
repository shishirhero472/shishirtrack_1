#!/usr/bin/env python3

################################################################################

# Copyright (c) 2023, Tinker Twins
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

################################################################################

# ROS 2 module imports
import rclpy # ROS 2 client library (rcl) for Python (built on rcl C API)
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy # Ouality of Service (tune communication between nodes)
import tf2_ros # ROS bindings for tf2 library to handle transforms
from std_msgs.msg import Int32, Float32, Header # Int32, Float32 and Header message classes
from geometry_msgs.msg import Point, TransformStamped # Point and TransformStamped message classes
from sensor_msgs.msg import JointState, Imu, LaserScan, Image # JointState, Imu, LaserScan and Image message classes
from tf_transformations import quaternion_from_euler # Euler angle representation to quaternion representation
from ament_index_python.packages import get_package_share_directory # Access package's shared directory path

# Python mudule imports
from cv_bridge import CvBridge, CvBridgeError # ROS bridge for opencv library to handle images
from gevent import pywsgi # Pure-Python gevent-friendly WSGI server
from geventwebsocket.handler import WebSocketHandler # Handler for WebSocket messages and lifecycle events
import socketio # Socket.IO realtime client and server
import numpy as np # Scientific computing
import base64 # Base64 binary-to-text encoding/decoding scheme
from io import BytesIO # Manipulate bytes data in memory
from PIL import Image # Python Imaging Library's (PIL's) Image module
import configparser # Parsing shared configuration file(s)
import autodrive_f1tenth.config as config # AutoDRIVE Ecosystem ROS 2 configuration for F1TENTH vehicle

################################################################################

# Global declarations
global autodrive_incoming_bridge, cv_bridge, publishers, tf_broadcaster
global throttle_command, steering_command, v2_throttle_command, v2_steering_command
tf_broadcaster = None
_bridge_event_logged = False

# Initialize vehicle control commands
throttle_command = config.throttle_command
steering_command = config.steering_command
v2_throttle_command = config.throttle_command
v2_steering_command = config.steering_command

#########################################################
# ROS 2 MESSAGE GENERATING FUNCTIONS
#########################################################

def create_int_msg(val):
    i = Int32()
    i.data = int(val)
    return i

def create_float_msg(val):
    f = Float32()
    f.data = float(val)
    return f

def create_joint_state_msg(joint_angle, joint_name, frame_id):
    js = JointState()
    js.header = Header()
    js.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    js.header.frame_id = frame_id
    js.name = [joint_name]
    js.position = [joint_angle]
    js.velocity = []
    js.effort = []
    return js

def create_point_msg(position):
    p = Point()
    p.x = position[0]
    p.y = position[1]
    p.z = position[2]
    return p

def create_imu_msg(orientation_quaternion, angular_velocity, linear_acceleration):
    imu = Imu()
    imu.header = Header()
    imu.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    imu.header.frame_id = 'imu'
    imu.orientation.x = orientation_quaternion[0]
    imu.orientation.y = orientation_quaternion[1]
    imu.orientation.z = orientation_quaternion[2]
    imu.orientation.w = orientation_quaternion[3]
    imu.orientation_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.angular_velocity.x = angular_velocity[0]
    imu.angular_velocity.y = angular_velocity[1]
    imu.angular_velocity.z = angular_velocity[2]
    imu.angular_velocity_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.linear_acceleration.x = linear_acceleration[0]
    imu.linear_acceleration.y = linear_acceleration[1]
    imu.linear_acceleration.z = linear_acceleration[2]
    imu.linear_acceleration_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    return imu

import gzip

def parse_lidar_array(s):
    """Parse AutoDRIVE LIDAR arrays from either gzip+base64 (newer source builds) or plain text."""
    try:
        return np.fromstring(gzip.decompress(base64.b64decode(s)).decode('utf-8'), dtype=float, sep='\n')
    except Exception:
        return np.fromstring(s, dtype=float, sep=' ')

def create_laser_scan_msg(lidar_scan_rate, lidar_range_array, lidar_intensity_array):
    ls = LaserScan()
    ls.header = Header()
    ls.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    ls.header.frame_id = 'lidar'
    ls.angle_min = -2.35619 # Minimum angle of laser scan (0 degrees)
    ls.angle_max = 2.35619 # Maximum angle of laser scan (270 degrees)
    ls.angle_increment = 0.004363323 # Angular resolution of laser scan (0.25 degree)
    ls.time_increment = (1 / lidar_scan_rate) / 360 # Time required to scan 1 degree
    ls.scan_time = ls.time_increment * 360 # Time required to complete a scan of 360 degrees
    ls.range_min = 0.06 # Minimum sensor range (in meters)
    ls.range_max = 10.0 # Maximum sensor range (in meters)
    ls.ranges = lidar_range_array
    ls.intensities = lidar_intensity_array
    return ls

def create_image_msg(image_array, frame_id):
    img = cv_bridge.cv2_to_imgmsg(image_array, encoding="rgb8")
    img.header = Header()
    img.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    img.header.frame_id = frame_id
    return img

def broadcast_transform(child_frame_id, parent_frame_id, position_tf, orientation_tf):
    global tf_broadcaster
    if tf_broadcaster is None:
        tf_broadcaster = tf2_ros.TransformBroadcaster(autodrive_incoming_bridge)
    tf = TransformStamped()
    tf.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    tf.header.frame_id = parent_frame_id
    tf.child_frame_id = child_frame_id
    tf.transform.translation.x = position_tf[0] # Pos X
    tf.transform.translation.y = position_tf[1] # Pos Y
    tf.transform.translation.z = position_tf[2] # Pos Z
    tf.transform.rotation.x = orientation_tf[0] # Quat X
    tf.transform.rotation.y = orientation_tf[1] # Quat Y
    tf.transform.rotation.z = orientation_tf[2] # Quat Z
    tf.transform.rotation.w = orientation_tf[3] # Quat W
    tf_broadcaster.sendTransform(tf)

#########################################################
# ROS 2 PUBLISHER FUNCTIONS
#########################################################

# VEHICLE DATA PUBLISHER FUNCTIONS

def publish_actuator_feedbacks(throttle, steering, prefix='pub_'):
    publishers[f'{prefix}throttle'].publish(create_float_msg(throttle))
    publishers[f'{prefix}steering'].publish(create_float_msg(steering))

def publish_encoder_data(encoder_angles, prefix='pub_', frame_prefix=''):
    publishers[f'{prefix}left_encoder'].publish(create_joint_state_msg(encoder_angles[0], f"{frame_prefix}left_encoder", f"{frame_prefix}left_encoder"))
    publishers[f'{prefix}right_encoder'].publish(create_joint_state_msg(encoder_angles[1], f"{frame_prefix}right_encoder", f"{frame_prefix}right_encoder"))

def publish_ips_data(position, prefix='pub_'):
    publishers[f'{prefix}ips'].publish(create_point_msg(position))

def publish_imu_data(orientation_quaternion, angular_velocity, linear_acceleration, prefix='pub_'):
    publishers[f'{prefix}imu'].publish(create_imu_msg(orientation_quaternion, angular_velocity, linear_acceleration))

def publish_lidar_scan(lidar_scan_rate, lidar_range_array, lidar_intensity_array, prefix='pub_'):
    publishers[f'{prefix}lidar'].publish(create_laser_scan_msg(lidar_scan_rate, lidar_range_array.tolist(), lidar_intensity_array.tolist()))

def publish_camera_images(front_camera_image):
    publishers['pub_front_camera'].publish(create_image_msg(front_camera_image, "front_camera"))

#########################################################
# WEBSOCKET SERVER INFRASTRUCTURE
#########################################################

# Initialize the server (allow all origins and auto-connect Unity EIO=4 clients
# that emit "Bridge" directly without sending a Socket.IO v4 namespace CONNECT).
import logging as _logging
_bridge_log_fh = _logging.FileHandler('/tmp/autodrive_bridge_debug.log', mode='w')
_bridge_log_fh.setFormatter(_logging.Formatter('%(asctime)s %(name)s %(levelname)s: %(message)s'))
_sio_logger = _logging.getLogger('autodrive.socketio')
_sio_logger.setLevel(_logging.WARNING)
_sio_logger.addHandler(_bridge_log_fh)
_eio_logger = _logging.getLogger('autodrive.engineio')
_eio_logger.setLevel(_logging.WARNING)
_eio_logger.addHandler(_bridge_log_fh)


class AutoDriveSocketIOServer(socketio.Server):
    def _handle_event(self, eio_sid, namespace, id, data):
        ns = namespace or '/'
        sid = self.manager.sid_from_eio_sid(eio_sid, ns)
        if not self.manager.is_connected(sid, ns):
            self._handle_connect(eio_sid, ns, None)
        return super()._handle_event(eio_sid, namespace, id, data)


sio = AutoDriveSocketIOServer(
    async_mode='gevent',
    cors_allowed_origins='*',
    logger=_sio_logger,
    engineio_logger=_eio_logger,
)

# Registering "connect" event handler for the server
@sio.on('connect')
def connect(sid, environ):
    print("Connected!", flush=True)

# Registering "Bridge" event handler for the server
@sio.on('Bridge')
def bridge(sid, data):
    global autodrive_incoming_bridge, cv_bridge, publishers, _bridge_event_logged
    global throttle_command, steering_command, v2_throttle_command, v2_steering_command
    if not _bridge_event_logged:
        print("BRIDGE EVENT RECEIVED — streaming telemetry & TF!", flush=True)
        _bridge_event_logged = True

    # Get package's shared directory path
    package_share_directory = get_package_share_directory('autodrive_f1tenth')

    # Wait for data to become available
    if data:
        # Try to read data from shared config file
        api_config = configparser.ConfigParser()
        try:
            api_config.read(package_share_directory+'/api_config.ini')
            # Update vehicle control commands
            throttle_command = float(api_config['f1tenth_1']['throttle_command'])
            steering_command = float(api_config['f1tenth_1']['steering_command'])
            if 'f1tenth_2' in api_config:
                v2_throttle_command = float(api_config['f1tenth_2']['throttle_command'])
                v2_steering_command = float(api_config['f1tenth_2']['steering_command'])

        # Pass if file cannot be read
        except:
            pass

        ########################################################################
        # VEHICLE DATA
        ########################################################################
        # Actuator feedbacks
        throttle = float(data["V1 Throttle"])
        steering = float(data["V1 Steering"])
        publish_actuator_feedbacks(throttle, steering)
        # Wheel encoders
        encoder_angles = np.fromstring(data["V1 Encoder Angles"], dtype=float, sep=' ')
        publish_encoder_data(encoder_angles)
        # IPS
        position = np.fromstring(data["V1 Position"], dtype=float, sep=' ')
        publish_ips_data(position)
        # IMU
        orientation_quaternion = np.fromstring(data["V1 Orientation Quaternion"], dtype=float, sep=' ')
        angular_velocity = np.fromstring(data["V1 Angular Velocity"], dtype=float, sep=' ')
        linear_acceleration = np.fromstring(data["V1 Linear Acceleration"], dtype=float, sep=' ')
        publish_imu_data(orientation_quaternion, angular_velocity, linear_acceleration)
        # Cooordinate transforms
        broadcast_transform("f1tenth_1", "map", position, orientation_quaternion) # Vehicle frame defined at center of rear axle
        broadcast_transform("left_encoder", "f1tenth_1", np.asarray([0.0, 0.12, 0.0]), quaternion_from_euler(0.0, 120*encoder_angles[0]%6.283, 0.0))
        broadcast_transform("right_encoder", "f1tenth_1", np.asarray([0.0, -0.12, 0.0]), quaternion_from_euler(0.0, 120*encoder_angles[1]%6.283, 0.0))
        broadcast_transform("ips", "f1tenth_1", np.asarray([0.08, 0.0, 0.055]), np.asarray([0.0, 0.0, 0.0, 1.0]))
        broadcast_transform("imu", "f1tenth_1", np.asarray([0.08, 0.0, 0.055]), np.asarray([0.0, 0.0, 0.0, 1.0]))
        broadcast_transform("lidar", "f1tenth_1", np.asarray([0.2733, 0.0, 0.096]), np.asarray([0.0, 0.0, 0.0, 1.0]))
        broadcast_transform("front_camera", "f1tenth_1", np.asarray([-0.015, 0.0, 0.15]), np.asarray([0, 0.0871557, 0, 0.9961947]))
        broadcast_transform("front_left_wheel", "f1tenth_1", np.asarray([0.33, 0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(steering))/(2*0.141537-2*0.0765*np.tan(steering)))))
        broadcast_transform("front_right_wheel", "f1tenth_1", np.asarray([0.33, -0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(steering))/(2*0.141537+2*0.0765*np.tan(steering)))))
        broadcast_transform("rear_left_wheel", "f1tenth_1", np.asarray([0.0, 0.118, 0.0]), quaternion_from_euler(0.0, encoder_angles[0]%6.283, 0.0))
        broadcast_transform("rear_right_wheel", "f1tenth_1", np.asarray([0.0, -0.118, 0.0]), quaternion_from_euler(0.0, encoder_angles[1]%6.283, 0.0))
        # LIDAR
        lidar_scan_rate = float(data["V1 LIDAR Scan Rate"])
        lidar_range_array = parse_lidar_array(data["V1 LIDAR Range Array"])
        lidar_intensity_array = parse_lidar_array(data["V1 LIDAR Intensity Array"])
        publish_lidar_scan(lidar_scan_rate, lidar_range_array, lidar_intensity_array)
        # Cameras (optional — don't block control commands if cv_bridge fails)
        try:
            if "V1 Front Camera Image" in data and data["V1 Front Camera Image"]:
                front_camera_image = np.asarray(Image.open(BytesIO(base64.b64decode(data["V1 Front Camera Image"]))))
                publish_camera_images(front_camera_image)
        except Exception as cam_exc:
            _sio_logger.warning('Camera publish skipped: %s', cam_exc)

        # Optional Vehicle 2 (f1tenth_2) telemetry & TF when present in multi-car scenes
        has_v2 = ("V2 Position" in data)
        if has_v2:
            try:
                v2_thr = float(data["V2 Throttle"])
                v2_str = float(data["V2 Steering"])
                publish_actuator_feedbacks(v2_thr, v2_str, prefix='pub_v2_')
                v2_enc = np.fromstring(data["V2 Encoder Angles"], dtype=float, sep=' ')
                publish_encoder_data(v2_enc, prefix='pub_v2_', frame_prefix='v2_')
                v2_pos = np.fromstring(data["V2 Position"], dtype=float, sep=' ')
                publish_ips_data(v2_pos, prefix='pub_v2_')
                v2_quat = np.fromstring(data["V2 Orientation Quaternion"], dtype=float, sep=' ')
                v2_ang_vel = np.fromstring(data["V2 Angular Velocity"], dtype=float, sep=' ')
                v2_lin_acc = np.fromstring(data["V2 Linear Acceleration"], dtype=float, sep=' ')
                publish_imu_data(v2_quat, v2_ang_vel, v2_lin_acc, prefix='pub_v2_')
                broadcast_transform("f1tenth_2", "map", v2_pos, v2_quat)
                if "V2 LIDAR Range Array" in data:
                    v2_rate = float(data["V2 LIDAR Scan Rate"])
                    v2_ranges = parse_lidar_array(data["V2 LIDAR Range Array"])
                    v2_int = parse_lidar_array(data.get("V2 LIDAR Intensity Array", "")) if "V2 LIDAR Intensity Array" in data else np.zeros_like(v2_ranges)
                    publish_lidar_scan(v2_rate, v2_ranges, v2_int, prefix='pub_v2_')
            except Exception as v2_exc:
                _sio_logger.warning('V2 telemetry error: %s', v2_exc)

        ########################################################################
        # CONTROL COMMANDS
        ########################################################################
        # Vehicle and traffic light control commands
        emit_data = {'V1 Throttle': str(throttle_command), 'V1 Steering': str(steering_command)}
        if has_v2:
            emit_data['V2 Throttle'] = str(v2_throttle_command)
            emit_data['V2 Steering'] = str(v2_steering_command)
        sio.emit('Bridge', data=emit_data)

#########################################################
# AUTODRIVE ROS 2 INCOMING BRIDGE INFRASTRUCTURE
#########################################################

def main():
    # Global declarations
    global autodrive_incoming_bridge, cv_bridge, publishers, tf_broadcaster
    global throttle_command, steering_command

    # ROS 2 infrastructure
    rclpy.init() # Initialize ROS 2 communication for this context
    autodrive_incoming_bridge = rclpy.create_node('autodrive_incoming_bridge') # Create ROS 2 node
    tf_broadcaster = tf2_ros.TransformBroadcaster(autodrive_incoming_bridge)
    qos_profile = QoSProfile( # Ouality of Service profile
        reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE, # Reliable (not best effort) communication
        history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST, # Keep/store only up to last N samples
        depth=1 # Queue (buffer) size/depth (only honored if the “history” policy was set to “keep last”)
        )
    cv_bridge = CvBridge() # ROS bridge object for opencv library to handle image data
    publishers = {e.name: autodrive_incoming_bridge.create_publisher(e.type, e.topic, qos_profile)
                  for e in config.pub_sub_dict.publishers} # Publishers

    # Recursive operations while node is alive
    while rclpy.ok():
        _inner_app = socketio.WSGIApp(sio) # Create socketio WSGI application
        def app(environ, start_response):
            if 'HTTP_UPGRADE' in environ:
                environ['HTTP_UPGRADE'] = environ['HTTP_UPGRADE'].lower()
            return _inner_app(environ, start_response)
        pywsgi.WSGIServer(('', 4567), app, handler_class=WebSocketHandler).serve_forever() # Deploy as a gevent WSGI server            
        rclpy.spin_once(autodrive_incoming_bridge) # Spin the node once
    
    autodrive_incoming_bridge.destroy_node() # Explicitly destroy the node
    rclpy.shutdown() # Shutdown this context

################################################################################

if __name__ == '__main__':
    main() # Call main function of AutoDRIVE Ecosystem ROS 2 incoming bridge
