from  carerobotapp.utils import exception_handler
from carerobotapp.configs.tasks import RobotParam
import numpy as np


@exception_handler
def lift(**kwargs):
    kwargs['robot_params'] = RobotParam
    node = kwargs.pop('node', None)
    agents = node.agents
    
    inp = kwargs.pop('inputs')
    if isinstance(inp, str):
        if inp=='lowest':
            inp = RobotParam.elev_range[0]
        elif inp=='highest':
            inp = RobotParam.elev_range[1]
        else:
            NotImplementedError
    # kwargs['inputs'] =  np.clip(inp, RobotParam.elev_range[0], RobotParam.elev_range[1])
    kwargs['inputs'] =  inp
    
    if not agents['lift'].send(kwargs)['isdone']:
        raise Exception('lift failed ...')
    return {'isdone': True}

@exception_handler
def dlift(**kwargs):
    """Lift the robot arm by a specified distance.

    Args:
        - node (CustomNode): The ROS node with lift-related agents.
        - data (dict): Task data, including 'inputs' key with format 'lift::distance'.
        - device_mode (str, optional): Mode suffix for agent names. Defaults to ''.
        - **kwargs: Additional keyword arguments (unused).

    Returns:
        - dict: Result with 'isdone' (bool) indicating success or failure.

    Raises:
        - KeyError: If 'inputs' or agent data is missing.
        - ValueError: If task format is invalid.
    """
    # liftstate_agent = node.agents[DEVICE_CLIENT_CONFIGS['lm_state']['agent_name'] + device_mode]
    # lift_agent = node.agents[DEVICE_CLIENT_CONFIGS['lift']['agent_name'] + device_mode]
    
    kwargs['robot_params'] = RobotParam
    node = kwargs.pop('node', None)
    lift_to = node.agents['lm_state'].get()['current_position'] + kwargs.pop('inputs', 0)
    return  lift(inputs=lift_to, node=node)