from  carerobotapp.utils import exception_handler
from pyconnect.utils import update_dict, data_info
from carerobotapp.configs.tasks import RobotParam, DMOVE_RANGE
from carerobotapp.utils import get_robot_mode, get_dtool_next_state, tool_dz_to_target_z
import numpy as np




@exception_handler
def movel(**kwargs):
    kwargs['robot_params'] = RobotParam
    node = kwargs.pop('node', None)
    agents = node.agents
    
    robot_mode = kwargs.get('mode', get_robot_mode(node=node))


    inp = kwargs.pop('inputs', None)
    inputs = {'relative': isinstance(inp, str) or inp is None}
    
    if not inputs['relative']:
        inputs['pose'] = inp
    else:
        if inp=='afterpnp':
            kwargs.update(RobotParam.arm_afterpnp[robot_mode])
        pos_keys = ['x', 'y', 'z']
        angle_keys = ['rx', 'ry', 'rz']
        dpose = {f'd{k}':float(kwargs.get(f'd{k}', 0.)) for k in pos_keys}
        dpose.update({f'd{k}':kwargs.get(f'd{k}', 0.)*np.pi/180. for k in angle_keys})
        
        current_pose = agents['robot_pose'].get()
        assert current_pose is not None
        
        current_pose = {k:v for k, v in zip(pos_keys+angle_keys, current_pose['pose'])}
        for k in pos_keys:
            if k in kwargs:
                dpose[f'd{k}'] = float(kwargs[k] - current_pose[k])
        for k in angle_keys:
            if k in kwargs:
                dpose[f'd{k}'] = float(kwargs[k]*np.pi/180. - current_pose[k])
        
        # drx and dry always move in opposite ???
        # dpose['drx'], dpose['dry'] = -dpose['drx'], -dpose['dry']
        inputs['pose'] = list(dpose.values())

    #
    inputs['speed'] = RobotParam.l_arm_speed * kwargs.get('speed', 1.0)
    inputs['acc'] = RobotParam.l_arm_accel * kwargs.get('speed', 1.0)
    inputs['wait'] =  kwargs.get('wait', True)


    return agents['movel'].send(inputs)


@exception_handler
def movej(**kwargs):
    node = kwargs.pop('node', None)
    agents = node.agents
    
    robot_mode = kwargs.get('mode', get_robot_mode(node=node))

    inputs = {'relative': 'inputs' not in kwargs}
    
    if 'inputs' in kwargs:
        angles = kwargs['inputs']
        if angles=='home':
            inputs['angles'] = RobotParam.arm_home[robot_mode]
        elif angles=='ready':
            inputs['angles'] = RobotParam.arm_ready[robot_mode]
        elif angles=='give':
            inputs['angles'] = RobotParam.arm_give[robot_mode]
        elif angles=='fold':
            inputs['angles'] = RobotParam.arm_fold[robot_mode]
        elif angles=='unfold':
            inputs['angles'] = RobotParam.arm_unfold[robot_mode]
        elif angles=='prefold':
            inputs['angles'] = RobotParam.arm_prefold[robot_mode]
        elif angles=='ready_open':
            inputs['angles'] = RobotParam.arm_ready_open[robot_mode]
        elif angles=='approach_lying':
            inputs['angles'] = RobotParam.arm_lying_approach_pose[robot_mode]
        elif angles=='withdraw':
            inputs['angles'] = RobotParam.arm_withdraw[robot_mode]
        # elif angles=='afterpick':
        #     inputs['angles'] = RobotParam.arm_afterpick[data.pop('mode', 'front')]
        elif 'pose' in angles:
            pose_ind = int(angles[4:])
            inputs['angles'] = RobotParam.arm_known_poses[pose_ind]
        else:
            # inputs['angles'] =  angles
            inputs['angles'] =  [el*np.pi/180 for el  in angles]
    else:
        angles = {f'dr{i}': kwargs[f'dr{i}']*np.pi/180. if f'dr{i}' in kwargs else 0. for i in range(7)}
        current_pose = agents['robot_pose'].get()
        assert current_pose is not None
        
        current_angles = current_pose['pose']['angle']
        for i in range(7):
            if f'r{i}' in kwargs:
                angles[f'dr{i}'] = kwargs[f'r{i}']*np.pi/180. - current_angles[i]
        # drx and dry always in opposite direction ???
        # angles['drx'] =  -angles['drx']
        # angles['dry'] =  -angles['dry']

        inputs['angles'] = list(angles.values())
    
    #   
    inputs['angles'] = [float(el) for el in inputs['angles']]
    inputs['speed'] = RobotParam.j_arm_speed * kwargs.get('speed', 1.0)
    inputs['acc'] = RobotParam.j_arm_accel * kwargs.get('speed', 1.0)
    inputs['wait'] = kwargs.get('wait', True)
    print(data_info(inputs))

    
    return agents['movej'].send(inputs)


@exception_handler
def movet(**kwargs):
    node = kwargs.pop('node', None)
    agents = node.agents
    
    # robot_mode = kwargs.get('mode', get_robot_mode(node=node))
    # kwargs['pose'] = kwargs.pop('pose',agents['robot_pose'].get()['pose'])

    inputs = {'mvtime': 0.0, 'wait':True, 'relative': True, 'motion_type':0} #0: Linear 1:Liner,impossible Joint 2: joint
    dmoves_dict={'dx':0., 'dy':0,'dz':0.,'drx':0., 'dry':0., 'drz':0.}
    for k,v in dmoves_dict.items():
        if k not in kwargs:
            continue
        val = kwargs.pop(k) if k!='dry' else -kwargs.pop(k) 
        dmoves_dict[k] = np.clip(val, DMOVE_RANGE[0], DMOVE_RANGE[1]) if k in['dx','dy','dz'] else val/180.*np.pi
    
    inputs['pose'] = [float(el) for el in dmoves_dict.values()]
    inputs['speed'] = RobotParam.l_arm_speed * kwargs.get('speed', 1.0)
    inputs['acc'] = RobotParam.l_arm_accel * kwargs.get('acc', 1.0)
    print(f'Arm different moves: {inputs["pose"]}')
    print(f'Next state: {get_dtool_next_state(node=node, dtool=inputs["pose"][:3])}')


    return agents['movet'].send(inputs)


@exception_handler
def movelf(**kwargs):
    node = kwargs.pop('node', None)
    agents = node.agents
    kwargs['mode'] = kwargs.get('mode', get_robot_mode(node=node))
    
    pos_keys = ['x', 'y', 'z', 'dx', 'dy', 'dz']
    angle_keys = ['rx', 'ry', 'rz', 'drx', 'dry', 'drz']
    current_pose = agents['robot_pose'].get()['pose']
    rx, ry, rz = current_pose[3:]*180/np.pi
    
    movel_data = {k:v for k, v in kwargs.items() if k not  in angle_keys}
    movet_data = {k:v for k, v in kwargs.items() if k not  in pos_keys}
    for k in ['rx', 'ry', 'rz']:
        if k in movet_data:
            movet_data[f'd{k}'] = movet_data[k] - eval(k)
    dry, drz = movet_data.pop('drz', 0.), movet_data.pop('dry', 0.)
    movet_data['dry'], movet_data['drz'] = dry, drz
    
    if not movel(**movel_data, node=node)['isdone']:
        raise Exception('movel failed ...')
    
    if not movet(**movet_data, node=node)['isdone']:
        raise Exception('movet failed ...')
    
    return {'isdone': True}

def arm_exception_handler(func):
    def wrapper(*args, **kwargs):
        try:
            ret0 = func(*args, **kwargs)
        except Exception as e:
            ret0 = {'isdone': False, 'msg': f"'Exception in {func.__name__}': {e}"}

        if ret0['isdone']:
            return ret0
        
        node=kwargs.get('node', None)
        # ret = movel(node=node,dz=100, wait=True)
        # if not ret['isdone']:
        #     return ret
        
        ret = movej(node=node, inputs='fold')
        if not ret['isdone']:
            return ret

        return ret0
        
    return wrapper