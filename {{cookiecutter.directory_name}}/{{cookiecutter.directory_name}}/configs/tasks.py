
from sensor_msgs.msg import Image
from pyconnect.ros.utils import encode_imgmsg
from configs.domain_10 import *


IMAGE_PUBLISH_CONFIGS = {
    'agent_name': 'find_result',
    'conn_type': 'pub',
    'data_interface': Image,
    'encode_func': encode_imgmsg,
    'do_log_msg': False,
}


PROMPT_CONFIGS = {
    'agent_name': 'prompt',
    'conn_type': 'pub',# pub/ service_client
    'need_verify': True,
    'do_log_viewer': False,
}


OBSERVATION_NODE_CONFIGS ={
    'agent_name': 'observation_node',
    'conn_name': 'observe',
    'do_log_msg': False,
}


SKILL_CONFIGS = {
    'detect': 'recognition',
    'find': 'recognition',
    'find_arm': 'recognition',
    'movel': 'arm',
    'movej': 'arm',
    'movet': 'arm',
    'movelf': 'arm',
    'place': 'place',
    'lift': 'lift',
    'dlift': 'lift',
    'move': 'mobile',
    'move_left': 'mobile',
    'move_right': 'mobile',
    'moveb': 'mobile',
    'moveb_direct': 'mobile',
    'shift': 'mobile',
    'forward': 'mobile',
    'moveh':'head',
    'grip':'grip',
}
SKILL_CONFIGS = {k:f'carerobotapp.skills.{v}' for k,v in SKILL_CONFIGS.items()}