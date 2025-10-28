
from sensor_msgs.msg import Image
from pyconnect.ros.utils import encode_imgmsg
from carerobotapp.configs.domain_10 import *
from carerobotapp.configs.guide_short import GUIDE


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
}


OBSERVATION_NODE_CONFIGS ={
    'agent_name': 'observation_node',
    'conn_name': 'observe',
    'do_log_msg': False,
    'do_log_viewer': False,
}


SKILL_CONFIGS = {
    'detect': 'recognition',
    'find': 'recognition',
    'find_arm': 'recognition',
    'grasp_succeed': 'recognition',
    'pick': 'pick',
    'fine_move': 'pick',
    'open_drawer': 'pick',
    'close_drawer': 'pick',
    'approach': 'approach',
    'approach_close': 'approach',
    'approach_closef': 'approach',
    'approachz': 'approach',
    'movel': 'arm',
    'movej': 'arm',
    'movet': 'arm',
    'movelf': 'arm',
    'place': 'place',
    'placep': 'place',
    'wipe': 'place',
    'init_arm': 'goto_ready',
    'init_pick': 'goto_ready',
    'lift': 'lift',
    'dlift': 'lift',
    'move': 'mobile',
    'move_left': 'mobile',
    'move_right': 'mobile',
    'moveb': 'mobile',
    'moveb_direct': 'mobile',
    'shift': 'mobile',
    'forward': 'mobile',
    'fold_arm': 'goto_ready',
    'unfold_arm': 'goto_ready',
    'moveh':'head',
    'grip':'grip',
    'llm': 'vlm',
    'vlm': 'vlm'
}
SKILL_CONFIGS = {k:f'carerobotapp.skills.{v}' for k,v in SKILL_CONFIGS.items()}

STANDING_OBJ_NAMES=['cup', 'can', 'bottle']
LYING_OBJ_NAMES=['phone', 'fork',' spoon', 'bread', 'banana']
# HAVING_HANDLE_OBJ_NAMES=['cup', 'spray bottle']
HAVING_HANDLE_OBJ_NAMES=[]