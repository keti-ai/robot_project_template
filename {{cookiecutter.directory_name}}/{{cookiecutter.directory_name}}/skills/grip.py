from  carerobotapp.utils import exception_handler
from carerobotapp.configs.tasks import RobotParam, GRIP_WIDTH_RANGE
import numpy as np


@exception_handler
def grip(**kwargs):
    kwargs['robot_params'] = RobotParam
    node = kwargs.pop('node', None)
    agents = node.agents
    inp = kwargs.pop('inputs')
    grip_width = RobotParam.grip_open if inp=='open' else RobotParam.grip_close if inp=='close' else int(inp)

    kwargs['inputs'] = int(np.clip(grip_width, GRIP_WIDTH_RANGE[0], GRIP_WIDTH_RANGE[1]))
    kwargs['force'] = kwargs.get('force', RobotParam.grip_min_force)
    
    return  agents['grip'].send(kwargs)

def gripper_state(node, success_range=[10, 500]):
    ret = node.agents['grip_state'].get()
    if ret is None:
        return None
    width = ret['finger_position']
    if width>900: # grasp sucess
        return 'open'
    elif width<success_range[0]:
        return 'close'
    elif success_range[0]<=width<=success_range[1]:
        return 'grasped'
    else:
        return 'failed'
    