from carerobotapp.utils import run_parallel_check, exception_handler, get_env_specs
from carerobotapp.skills.arm import movej
from carerobotapp.skills.head import moveh
from carerobotapp.skills.lift import lift
from carerobotapp.configs.tasks import RobotParam, ENV
from pyconnect.utils import update_dict
import numpy as np

def check_current_loc(node, loc):
    loc0 = node.agents['mobile_pose'].get()
    return np.linalg.norm([loc['x'] - loc0['x'], loc['y'] - loc0['y']]) < 100
    



@exception_handler
def moveb_direct(node, **kwargs):
    agents = node.agents   
    loc0 = agents['mobile_pose'].get()
    x, y, theta = loc0['x'], loc0['y'], loc0['theta']
    for k in ['x', 'y', 'theta']:
        current = eval(k)
        kwargs[k] = kwargs.get(k, current)
        kwargs[f'd{k}'] = kwargs.get(f'd{k}',kwargs[k] - current)
        if k=='theta':
            kwargs[k] = current if abs(kwargs[f'd{k}'])<5 else kwargs[k]
        else:
            kwargs[k] = current if abs(kwargs[f'd{k}'])<100 else kwargs[k]

    return agents['moveb_direct'].send(kwargs)


@exception_handler
def moveb(node, **kwargs):
    agents = node.agents   

    inp = kwargs.get('inputs', None)
    if isinstance(inp, str):
        if inp not in [env_cfgs.get('label', None) for env_cfgs in ENV.values()]:
            raise Exception(f'{inp} label not in ENV [configs.domain]')
        return agents['moveb'].send(kwargs)
    
    return moveb_direct(node=node, **kwargs)

@exception_handler
def forward(node, **kwargs):
    inp = kwargs.get('inputs')
    if abs(inp)<20:
        return {'isdone': True}
    
    # theta = node.agents['mobile_pose'].get()['theta']
    return node.agents['forward'].send(kwargs)
    # if not ret['isdone']:
    #     return ret
    
    # return moveb(node=node, theta=theta)


@exception_handler
def shift(node, **kwargs):
    agents = node.agents    
    
    loc0 = agents['mobile_pose'].get()
    x0, y0, theta0 = loc0['x'], loc0['y'], loc0['theta']
    
    x, y, theta = kwargs.get('x', x0), kwargs.get('y', y0), kwargs.get('theta', theta0)
    dx, dy, dtheta = kwargs.get('dx', x-x0), kwargs.get('dy', y-y0), kwargs.get('dtheta', theta-theta0)
    theta = theta0 + dtheta
    
    ori = np.arctan2(dy, dx)*180/np.pi
    distance = np.linalg.norm([dx,dy])
    
    if abs(ori)<5:
        # ret = agents['forward'].send({'inputs': distance, 'wait':True})
        ret = forward(node=node, inputs=distance, wait=True)
        if not ret['isdone']:
            return ret
    elif abs(ori)>175:
        ret = forward(node=node, inputs=-distance, wait=True)
        if not ret['isdone']:
            return ret
    else: 
        ret = moveb_direct(node=node, theta=ori, wait=True)
        if not ret['isdone']:
            return ret
        dtheta = ori - theta0
        
        # ret = moveb_direct(node=node, x=x, y=y, wait=True)
        ret = forward(node=node, inputs=distance, wait=True)
        if not ret['isdone']:
            return ret
    if 5<abs(dtheta)<175:    
        return moveb_direct(node=node, theta=theta, wait=True)
    
    return {'isdone': True}

@exception_handler
def move(node, **kwargs):
    agents = node.agents   

    env_name = kwargs.pop('inputs')
    # env_name = RobotParam.env.get(inp, {})
    env = get_env_specs(env_name, ENV)

    env_loc = env.get('loc', None)
    robot_mode = env.get('default_mode', 'front') 
    dforward = env.get('dforward', 250) 
    dshift = env.get('dshift', -250) 
    robot_mode = kwargs.get('mode', robot_mode) 

    turn_deg = -90 if robot_mode=='right' else 90 if robot_mode=='left' else 0
    dforward =  0 if robot_mode=='front' else dforward
    dshift =  0 if robot_mode=='front' else dshift
    
    is_current_loc = False
    if env_loc is None:
        kwargs['inputs']=env.get('label', env_name)
    else:
        robot_ori, turn_ori = env_loc['theta']*np.pi/180,  (env_loc['theta']+turn_deg)*np.pi/180


        env_loc['x'] += dforward*np.cos(robot_ori) + dshift*np.cos(turn_ori)
        env_loc['y'] += dforward*np.sin(robot_ori) + dshift*np.sin(turn_ori)
        env_loc['theta'] += turn_deg
        kwargs.update(env_loc)
        
        is_current_loc =  check_current_loc(node, env_loc)
            
    
    if is_current_loc:
        ret = agents['turn'].send({'inputs':env_loc['theta']-agents['mobile_pose'].get()['theta'], 'wait':True})
        if not ret['isdone']:
            return ret
    # lift down, moving 
    else:
        ret = movej(node=node, inputs='fold', mode=robot_mode)
        if not ret['isdone']:
            return ret
        
        kwargs.update({'wait':True})
        if not run_parallel_check(funcs=[
            lambda : moveh(ry="straight", rz='front', node=node),
            lambda : lift(node=node, inputs='home', mode='front'),
            # lambda : agents['moveb'].send(kwargs),
            lambda : moveb(node=node, **kwargs) ,
        ]) ['isdone']:
            raise  Exception('moveh/lift/moveb failed ...')
    
    # ret = moveh(node=node, ry='straight', rz=robot_mode, wait=True)
    # if not ret['isdone']:
    #     return ret
    
    ret = run_parallel_check(funcs=[
        lambda : moveh(node=node, ry='straight', rz=robot_mode, wait=True),
        lambda : lift(node=node, inputs='home', mode=robot_mode, wait=True),
        lambda : movej(node=node, inputs='fold', mode=robot_mode, wait=True)
    ])
    if not ret['isdone']:
        return ret
    
    return {'isdone': True, 'robot_mode':robot_mode, 'handle': env.get('handle', None)}

@exception_handler
def move_left(node, **kwargs):
    return move(node=node, mode='left', **kwargs)

@exception_handler
def move_right(node, **kwargs):
    return move(node=node, mode='right', **kwargs)





