
# from carerobotapp.configs.device_funcs import *
from pyconnect.ros.utils import get_image_sub_configs, get_service_client_configs, get_sub_configs, get_caminfo_sub_configs
from pyconnect.utils import evaluate
import math, numpy as np
from rclpy.qos import ReliabilityPolicy, QoSProfile
from pydevice.arm.xarm_client import client_cfgs as arm_client_cfgs
from pydevice.mobile.slamtec_client import client_cfgs as mobile_client_cfgs
from pydevice.lift.dynamixel_client import client_cfgs as lift_client_cfgs
from pydevice.head.dynamixel_client import client_cfgs as head_client_cfgs
from pydevice.gripper.koras_client import client_cfgs as grip_client_cfgs


cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
SENSOR_CONFIGS = [
    get_image_sub_configs(agent_name='head_rgb', conn_name='/femto/color/image_raw/compressed', qos=cam_qos),
    get_image_sub_configs(agent_name='head_depth', conn_name='/femto/depth/image_raw/compressedDepth', qos=cam_qos),
    get_caminfo_sub_configs(agent_name='head_caminfo', conn_name='/femto/color/camera_info'),
    # get_image_sub_configs(agent_name='wrist_rgb', conn_name='/camera/camera/color/image', qos=cam_qos),
    # get_image_sub_configs(agent_name='wrist_depth', conn_name='/camera/camera/depth/image_raw', qos=cam_qos),
    # get_caminfo_sub_configs(agent_name='wrist_caminfo', conn_name='/camera/camera/color/camera_info'),
    get_service_client_configs(agent_name='rs_raw'),
]
ARM_CONTROL_CONFIGS = arm_client_cfgs
ARM_CONTROL_CONFIGS += mobile_client_cfgs
ARM_CONTROL_CONFIGS += lift_client_cfgs
ARM_CONTROL_CONFIGS += head_client_cfgs
ARM_CONTROL_CONFIGS += grip_client_cfgs

DEVICE_CLIENT_CONFIGS = SENSOR_CONFIGS + ARM_CONTROL_CONFIGS





