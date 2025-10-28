from  carerobotapp.utils import exception_handler
from carerobotapp.configs.tasks import RobotParam
from carerobotapp.utils import get_robot_mode
import numpy as np


@exception_handler
def moveh(**kwargs):
    # kwargs['robot_params'] = RobotParam
    node = kwargs.pop('node', None)
    agents = node.agents
    inp = kwargs.pop('inputs', None)
    
    #
    if isinstance(inp, str):
        for el in inp.split(','):
            el = el.strip().lower()
            if el in list(RobotParam.head_ry.keys()):
                kwargs['ry'] = el
            elif el in list(RobotParam.head_rz.keys()):
                kwargs['rz'] = el
        
    
    head_state =  agents['head_state'].get()
    kwargs['ry']  =kwargs.get('ry', head_state['current_ry'] )
    kwargs['rz']  =kwargs.get('rz', head_state['current_rz'] )
    
    if not agents['moveh'].send(kwargs)['isdone']:
        raise Exception('movel failed ...')
    return {'isdone': True}
 