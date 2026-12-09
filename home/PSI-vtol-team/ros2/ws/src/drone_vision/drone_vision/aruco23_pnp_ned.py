"""Single ROS2 node replacing YOLO, RealSense-depth estimator and camera_to_ned.

/ vt... camera color (sensor_msgs/Image)
      + calibrated CameraInfo (same color resolution)
      + PX4 VehicleLocalPosition and VehicleAttitude
      -> /vision/aruco23/camera_xyz (geometry_msgs/PointStamped)
      -> /target/ned (std_msgs/Float32MultiArray [N,E,D,yaw,valid])

No depth frame is subscribed to: OpenCV solvePnP uses known physical marker side.
Reprojection and stale-telemetry gates prevent publication of valid coordinates
when confidence inputs are missing. Camera optical->body extrinsics MUST be checked.
"""
import math
import time
import traceback

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32MultiArray, Bool, Float32

from .aruco23_core import (detect_id23, estimate_marker_pose,
                           marker_camera_to_ned, quaternion_wxyz_to_rotation,
                           DEFAULT_CAMERA_TO_BODY_FRD)


class Aruco23PnPNedNode(Node):
    def __init__(self):
        super().__init__('aruco23_pnp_ned')
        defaults = dict(
            image_topic='/camera/camera/color/image_raw',
            camera_info_topic='/camera/camera/color/camera_info',
            local_position_topic='/fmu/out/vehicle_local_position_v1',
            attitude_topic='/fmu/out/vehicle_attitude',
            target_ned_topic='/target/ned',
            camera_xyz_topic='/vision/aruco23/camera_xyz',
            debug_image_topic='/vision/aruco23/debug_image',
            detected_topic='/vision/aruco23/detected',
            optical_z_topic='/vision/aruco23/optical_z_m',
            reprojection_topic='/vision/aruco23/reprojection_rmse_px',
            marker_size_m=0.18,  # user MUST measure actual BLACK square side
            camera_offset_forward_m=0.0,
            camera_offset_right_m=0.0,
            camera_offset_down_m=0.0,
            camera_to_body_rotation=[float(x) for x in DEFAULT_CAMERA_TO_BODY_FRD.flat],
            max_status_age_s=0.5,
            max_marker_distance_m=8.0,
            max_reprojection_rmse_px=8.0,
            min_optical_z_m=0.15,
            max_processing_side=960,
            publish_debug_image=True,
            allow_template_recovery=True,
        )
        for key,value in defaults.items():
            self.declare_parameter(key,value)
        get = lambda key:self.get_parameter(key).value
        self.marker_size=float(get('marker_size_m'))
        self.camera_offset=np.array([get('camera_offset_forward_m'),
                                     get('camera_offset_right_m'),
                                     get('camera_offset_down_m')], dtype=float)
        self.rot_cam_body=np.asarray(get('camera_to_body_rotation'),dtype=float).reshape(3,3)
        if not np.allclose(self.rot_cam_body.T@self.rot_cam_body,np.eye(3),atol=.005) or np.linalg.det(self.rot_cam_body)<.995:
            raise ValueError('camera_to_body_rotation must be an orthogonal proper rotation matrix')
        self.marker_size_valid = math.isfinite(self.marker_size) and 0.0 < self.marker_size < 10.0
        if not self.marker_size_valid:
            self.get_logger().error(
                'marker_size_m is not a measured positive width in meters; '
                'PnP coordinates are disabled until it is supplied. Node remains active.'
            )
        self.get_logger().warn('CAMERA AXES configured per user: body-forward=-camera-X and body-right=-camera-Y. Verify actual mounting before flight!')
        self.bridge=CvBridge()
        self.cam_info=None
        self.position=None
        self.position_valid=False
        self.xy_valid=False
        self.z_valid=False
        self.pos_time=-1e10
        self.q_body_ned=None
        self.attitude_time=-1e10
        self.counter=0
        self.age_limit=float(get('max_status_age_s'))
        self.max_distance=float(get('max_marker_distance_m'))
        self.max_rmse=float(get('max_reprojection_rmse_px'))
        self.min_z=float(get('min_optical_z_m'))
        self.max_processing_side=int(get('max_processing_side'))
        self.recovery=bool(get('allow_template_recovery'))
        self.show_debug=bool(get('publish_debug_image'))
        self.target_pub=self.create_publisher(Float32MultiArray,str(get('target_ned_topic')),10)
        self.xyz_pub=self.create_publisher(PointStamped,str(get('camera_xyz_topic')),10)
        self.status_pub=self.create_publisher(Bool,str(get('detected_topic')),10)
        self.depth_pub=self.create_publisher(Float32,str(get('optical_z_topic')),10)
        self.reproj_pub=self.create_publisher(Float32,str(get('reprojection_topic')),10)
        if self.show_debug:
            self.debug_pub=self.create_publisher(Image,str(get('debug_image_topic')),5)
        px4_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE)
        image_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(CameraInfo,str(get('camera_info_topic')),self.on_info,image_qos)
        self.create_subscription(VehicleLocalPosition,str(get('local_position_topic')),self.on_pos,px4_qos)
        self.create_subscription(VehicleAttitude,str(get('attitude_topic')),self.on_att,px4_qos)
        self.create_subscription(Image,str(get('image_topic')),self.on_image,image_qos)
        self.get_logger().info(f'OpenCV ArUco DICT_4X4_50 ID23, side={self.marker_size:.5f} m -> /target/ned')
        self.get_logger().info('Coordinates will be VALID only when image, camera intrinsics, local position and attitude are available.')

    def on_info(self,msg):
        if msg.width<1 or msg.height<1 or msg.k[0]<=0 or msg.k[4]<=0:
            return
        # cv2.solvePnP can model plumb_bob or rational_polynomial,
        # not fisheye/equidistant with these coefficients.
        if msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
            self.get_logger().error(f'Unsupported camera distortion model {msg.distortion_model!r}: rectify RGB before using.')
            self.cam_info=None
            return
        if len(msg.d) not in (0,4,5,8,12,14):
            self.get_logger().error('Unsupported distortion vector length')
            self.cam_info=None
            return
        K=np.asarray(msg.k,dtype=float).reshape(3,3)
        D=np.asarray(msg.d if msg.d else [0,0,0,0,0],dtype=float)
        if np.all(np.isfinite(K)) and np.all(np.isfinite(D)):
            self.cam_info=(int(msg.width),int(msg.height),K,D)

    def on_pos(self,msg):
        xyz=np.array([msg.x,msg.y,msg.z],dtype=float)
        self.xy_valid=bool(getattr(msg,'xy_valid',True))
        self.z_valid=bool(getattr(msg,'z_valid',True))
        self.position_valid=self.xy_valid and self.z_valid
        # Keep finite PX4 coordinates for NED diagnostics even when the EKF
        # marks XY/Z invalid. The published validity field remains false so
        # flight controllers can reject these diagnostic-only numbers.
        if np.all(np.isfinite(xyz)):
            self.position=xyz
            self.pos_time=time.monotonic()
        else:
            self.position=None
            self.pos_time=-1e10

    def on_att(self,msg):
        try:
            quat=np.asarray(msg.q,dtype=float).reshape(4)
            quaternion_wxyz_to_rotation(quat)
            self.q_body_ned=quat
            self.attitude_time=time.monotonic()
        except (ValueError,TypeError):
            pass

    def invalid(self):
        self.status_pub.publish(Bool(data=False))
        self.target_pub.publish(Float32MultiArray(data=[math.nan,math.nan,math.nan,math.nan,0.0]))

    def draw_debug(self,bgr,msg,obs,pose,valid,detail):
        if not self.show_debug:
            return
        display=bgr.copy()
        if obs is not None:
            corners=np.rint(obs.corners).astype(np.int32)
            cv2.polylines(display,[corners],True,(20,220,50),3)
            cx,cy=np.mean(obs.corners,axis=0)
            cv2.circle(display,(round(float(cx)),round(float(cy))),7,(20,50,240),-1)
            cv2.putText(display,f'ID23 {obs.method}',(max(0,int(cx)-180),max(25,int(cy)-20)),
                        cv2.FONT_HERSHEY_SIMPLEX,.7,(40,255,40),2)
        if pose is not None:
            cv2.putText(display,'PnP Z = %.3f m  XYZ = [%.3f, %.3f, %.3f] m' %
                        (pose.tvec_camera_xyz_m[2],*pose.tvec_camera_xyz_m),
                        (20,40),cv2.FONT_HERSHEY_SIMPLEX,.62,(0,255,255),2)
        cv2.putText(display,('VALID' if valid else 'INVALID')+' | '+detail[:90],
                    (20,75),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,255) if not valid else (0,240,60),2)
        out=self.bridge.cv2_to_imgmsg(display,encoding='bgr8')
        out.header=msg.header
        self.debug_pub.publish(out)

    def on_image(self,msg):
        self.counter+=1
        try:
            bgr=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            obs=detect_id23(bgr,max_processing_side=self.max_processing_side,
                            use_recovery=self.recovery)
        except Exception as exc:
            self.get_logger().error('CV failed: '+repr(exc))
            self.invalid()
            return
        if obs is None:
            self.invalid()
            self.draw_debug(bgr,msg,None,None,False,'no ID23 detected')
            return
        if not self.marker_size_valid:
            self.invalid()
            self.draw_debug(bgr,msg,obs,None,False,'set measured marker_size_m in meters')
            return
        if self.cam_info is None:
            self.invalid()
            self.draw_debug(bgr,msg,obs,None,False,'waiting for CAMERA INFO / calibrated K')
            return
        width,height,K,D=self.cam_info
        if width!=bgr.shape[1] or height!=bgr.shape[0]:
            self.invalid()
            self.draw_debug(bgr,msg,obs,None,False,'camera_info size != image size')
            return
        try:
            pose=estimate_marker_pose(obs.corners,self.marker_size,K,D,self.max_rmse)
        except (ValueError,cv2.error) as exc:
            self.get_logger().error('PnP invalid: '+repr(exc))
            pose=None
        if pose is None or not self.min_z < pose.tvec_camera_xyz_m[2] < self.max_distance:
            self.invalid()
            self.draw_debug(bgr,msg,obs,pose,False,'PnP rejected (rmse, distance or calibration)')
            return
        xyz=PointStamped()
        xyz.header=msg.header
        xyz.point.x=float(pose.tvec_camera_xyz_m[0])
        xyz.point.y=float(pose.tvec_camera_xyz_m[1])
        xyz.point.z=float(pose.tvec_camera_xyz_m[2])
        self.xyz_pub.publish(xyz)
        self.depth_pub.publish(Float32(data=float(pose.tvec_camera_xyz_m[2])))
        self.reproj_pub.publish(Float32(data=float(pose.reprojection_rmse_px)))
        now=time.monotonic()
        if (self.position is None or self.q_body_ned is None or
            now-self.pos_time > self.age_limit or now-self.attitude_time > self.age_limit):
            self.invalid()
            self.draw_debug(bgr,msg,obs,pose,False,'waiting for FRESH PX4 position + attitude')
            return
        try:
            target=marker_camera_to_ned(pose.tvec_camera_xyz_m,self.position,self.q_body_ned,
                                        self.camera_offset,self.rot_cam_body)
            R=quaternion_wxyz_to_rotation(self.q_body_ned)
            # Hold vehicle's present heading, rather than guessing landing-pad yaw.
            yaw=math.atan2(float(R[1,0]),float(R[0,0]))
            target_valid=bool(self.position_valid)
            self.target_pub.publish(Float32MultiArray(data=[
                float(target[0]),float(target[1]),float(target[2]),float(yaw),
                1.0 if target_valid else 0.0]))
            self.status_pub.publish(Bool(data=target_valid))
            if target_valid:
                self.draw_debug(bgr,msg,obs,pose,True,'NED ready; frame extrinsics require checking')
            else:
                self.draw_debug(
                    bgr,msg,obs,pose,False,
                    f'NED numeric only; PX4 xy_valid={self.xy_valid} z_valid={self.z_valid}',
                )
        except Exception as exc:
            self.get_logger().error('NED transform failed: '+repr(exc))
            self.invalid()
            self.draw_debug(bgr,msg,obs,pose,False,'NED transform error')


def main(args=None):
    rclpy.init(args=args)
    node=None
    try:
        node=Aruco23PnPNedNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()
