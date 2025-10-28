
from pyconnect.utils import dict2str, data_info, Timer, run_parallel, update_dict
from pyconnect.ros.utils import exception_handler
import numpy as np, time, cv2, os
from pyinterfaces.utils import visualize_pred, show_box_on_rgb
from pyinterfaces.grasppose import GraspGroup

from carerobotapp.configs.tasks import DETECTOR_SERVERS, FIND_CONFIGS, FIND2_CONFIGS, TRACK_CONFIGS, OBJECT_LYING, TOOL_LENGHT
from carerobotapp.configs.tasks import  APPROACH_CONFIGS, RobotParam, DEVICE_CLIENT_CONFIGS, STANDING_OBJ_NAMES, LYING_OBJ_NAMES, HAVING_HANDLE_OBJ_NAMES
from carerobotapp.skills.calibrattion import Head2BaseCalibration
from carerobotapp.utils import init_detect_client, exception_handler, get_robot_mode
from carerobotapp.skills.head import moveh
from carerobotapp.skills.mobile import move

detect_clients = {k:init_detect_client(v) for k, v in DETECTOR_SERVERS.items()}

calib = Head2BaseCalibration()

def obj_laid(obj_name, noraml_yz, horizon_plan_yz):
    for el in STANDING_OBJ_NAMES:
        if el in obj_name:
            return False
    for el in LYING_OBJ_NAMES:
        if el in obj_name:
            return True
    return abs(np.dot(noraml_yz, horizon_plan_yz))>0.5

def mass_percentages(obj_name, mask, box, obj_laid):
    
    if obj_laid:
        return 50, 50
    
    having_handle = False
    for el in HAVING_HANDLE_OBJ_NAMES:
        if el in obj_name:
            having_handle=True
            break
    if not having_handle:
        return 50, 50
    
    x0, y0, x1, y1 = box
    xc = (x0+x1)//2
    mask_left = mask[:, x0: xc]
    left_percent = round(np.sum(mask_left)/np.sum(mask)*100,2)
    return left_percent, 100-left_percent
    
    
def publish_image(node, rgb):
    for _ in range(10):
        node.agents['find_result'].send(rgb)

def log_result_data(node, data):
    node.agents['find_result'].log_msg(data)
    
    

@exception_handler
def detect(node, **kwargs):
    """Detect objects using camera data.

    Args:
        - node (CustomNode): The ROS node with camera and result agents.
        - data (dict): Task data with 'inputs' (format 'detect::obj_name').
        - show_mode (str, optional): Mode suffix for show agents. Defaults to ''.
        - device_mode (str, optional): Mode suffix for device agents. Defaults to ''.
        - camera (str, optional): Camera type from CONFIGS. Defaults to CONFIGS['camera'].
        - **kwargs: Additional keyword arguments (unused).

    Returns:
        - dict: Result with 'isdone' (bool), 'ins' (dict of object info), and 'head_state'.

    Raises:
        - KeyError: If agent data or 'inputs' format is invalid.
    """
    inp = kwargs.pop('inputs', None)
    keep_orientation = kwargs.pop('keep_orientation', False)
    obj_names = kwargs.pop('obj_names', None)
    deeper = kwargs.pop('deeper', False)
    if inp is None and obj_names is None:
        raise Exception(f'obj_names : {obj_names}, inputs:{inp}')
    if obj_names is None:
        obj_names = [el.strip() for el in inp.split(',')]
    kwargs['caption'] = '. '.join(obj_names)
    
    agents = node.agents
    camera =  kwargs.pop('camera', FIND_CONFIGS['camera'])
    detector =  kwargs.pop('detector', FIND_CONFIGS['detector'])
    
    detect_params={k:kwargs.pop(k, v) for k,v in FIND_CONFIGS['params'].items()}
    detect_params['detector'] = detector
    
    # get data
    if camera=='head':
        rgb, depth,cam_params, head_state= run_parallel(funcs=[
            lambda : agents[f'{camera}_rgb'].get(),
            lambda : agents[f'{camera}_depth'].get(),
            lambda : agents[f'{camera}_caminfo'].get(),
            lambda : agents['head_state'].get(),
        ])
        if rgb is None:
            raise Exception(f'{camera}_rgb: {rgb}')
        rgb = rgb['im']
        if depth is None:
            raise Exception(f'{camera}_depth: {depth}')
        depth = depth['im']
        if cam_params is None:
            raise Exception(f'{camera}_caminfo: {cam_params}')
        cam_params = cam_params['cam_params']

    elif camera=='rs_raw':
        data_raw, head_state= run_parallel(funcs=[
            lambda : agents[camera].get(),
            lambda : agents['head_state'].get(),
        ])
        if data_raw is None:
            raise Exception(f'{camera}: {data_raw}')
        rgb, depth, cam_params = data_raw['rgb'], data_raw['depth'], data_raw['cam_params']
        
    if head_state is None:
        raise Exception(f'head_state: {head_state}')
        
        
    robot_mode = get_robot_mode(node=node)

    
    # detect
    kwargs['rgb'] = rgb
    ins = detect_clients['vlms'].send(update_dict(detect_params, kwargs))
    if ins is None:
        raise Exception(f'detected ins: {data_info(ins)} ...')
    rgb_out = visualize_pred(rgb=rgb, pred=ins)
    publish_image(node=node, rgb=rgb_out)
    log_result_data(node=node, data={'rgb': rgb, 'depth': depth, 'out': rgb_out})
    
    ins.normal_vectors = ins.get_cluster_normalvectors(depth=depth, cam_params=cam_params, weights=[[0,0],[1,1],[1,1]])
    ins.min_depths = ins.get_cluster_depths(depth=depth, mode='min')
    ins.median_depths = ins.get_cluster_depths(depth=depth, mode='median')
    ins.bound_depths = ins.get_cluster_depths(depth=depth, mode='max', bound_pixels=True)
    ins.locs_3d = ins.get_cluster_locs_3d(depth=depth, cam_params=cam_params,cluster_depths=ins.median_depths)
    
    
    if 'grasp' not in detector:
        calib_func = lambda xc,yc,obj_depth: calib.convert_head_to_base_point(robot_mode,
                    xc, yc, obj_depth,head_state['current_ry'], head_state['current_rz'])[:3]
        ins.poses_3d = ins.get_cluster_calibrated_3d(depth=depth, calib_func=calib_func, cluster_depths=ins.median_depths)
    
    wrist_angle_rad= RobotParam.approach_wrist_angle*np.pi/180
    horizon_plan_yz = np.array([-np.cos(wrist_angle_rad), -np.sin(wrist_angle_rad)])
    
         
    out = {}
    for obj_name in obj_names:
        out[obj_name] = {}
        #check lying
        v = np.array(ins.normal_vectors[obj_name])
        v_yz = v[1:]
        v_yz = v_yz / np.linalg.norm(v_yz)
        out[obj_name]['loc_3d'] = ins.locs_3d[obj_name]
        out[obj_name]['box'] = ins.label_clusters[obj_name].boxes[0,:]
        out[obj_name]['normal_vector_yz'] = v_yz
        out[obj_name]['horizon_plan_yz'] = horizon_plan_yz
        out[obj_name]['islying'] = obj_laid(obj_name, v_yz, horizon_plan_yz)
        # out[obj_name]['depths'] = [ins.min_depths[obj_name], ins.median_depths[obj_name], ins.bound_depths[obj_name]]
        out[obj_name]['depths'] = {'obj_min': ins.min_depths[obj_name], 'obj_median': ins.median_depths[obj_name], 'bound': ins.bound_depths[obj_name]}
        out[obj_name]['depths'] = {k: None if v is None else v-TOOL_LENGHT for k,v in out[obj_name]['depths'].items()}
        
        try:
            out[obj_name]['mass_percents'] = mass_percentages(obj_name, ins.label_clusters[obj_name].masks[0],out[obj_name]['box'], out[obj_name]['islying'])
        except:
            out[obj_name]['mass_percents'] =  [50, 50]
        
        if 'grasp' in detector:
            
            # estimate x,y
            gg = ins.graspposes[obj_name]
            # x,y = gg.centers_3d(depth=depth, cam_params=cam_params)[0,:2]
            x,y = ins.locs_3d[obj_name][:2]
            y -= 65

            rx = node.agents['robot_pose'].get()['pose'][3]*180/np.pi
            rx = abs(90 + rx)
            to_pick_lying_obj = rx>40
            # estimate z
            v0, v1 = out[obj_name]['depths']['obj_median'], out[obj_name]['depths']['bound']
            # out[obj_name]['depths']['final'] = (v0 + v1)/2 if to_pick_lying_obj else v0 + 60
            
            alpha = 0.99 if deeper else 0.5
            out[obj_name]['depths']['final'] = v0 + min(((1-alpha)*v0 + alpha*v1) - v0, 60)
            z = out[obj_name]['depths']['final']

            # estimate theta and width
            

            # theta0 = gg.inplane_thetas[(0,0)]*180/np.pi if to_pick_lying_obj else 0      # set picking angle to 0 for standing obj
            theta = gg.inplane_thetas[(0,0)]*180/np.pi
            if not keep_orientation and not to_pick_lying_obj:
                theta=0
            width = float(gg.widths(depth=depth, cam_params=cam_params)[0,...])
            
        
            out[obj_name]['grasppose'] = [x,y,z, theta, width]
        else:
            out[obj_name]['pose_3d'] = ins.poses_3d[obj_name]


    return {'isdone': len(ins)>0, 'ins':out, }


@exception_handler
def find_once(**kwargs):
    """Find objects by scanning with head movement.

    Args:
        - node (CustomNode): The ROS node with movement and detection agents.
        - data (dict): Task data with 'inputs' (format 'find::obj_name').
        - show_mode (str, optional): Mode suffix for show agents. Defaults to ''.
        - device_mode (str, optional): Mode suffix for device agents. Defaults to ''.
        - **kwargs: Additional keyword arguments passed to `detect`.

    Returns:
        - dict: Result with 'isdone' (bool) and 'ins' (dict of object info).

    Raises:
        - KeyError: If agent data or 'inputs' format is invalid.
    """
    node = kwargs.pop('node', None)
    loc = kwargs.get('loc', None)
    # if loc!='current_loc':
    
    if loc is not None and not APPROACH_CONFIGS['not_move']:
        ret = move(node=node, inputs=loc)
        if not ret['isdone']:
            return ret
        robot_mode = ret['robot_mode']        
    else:
        robot_mode = get_robot_mode(node=node)
    robot_mode = kwargs.pop('mode',robot_mode)
    # view = kwargs.pop('view', 'straight')
    view = kwargs.pop('view', 'down')
    moveh(node=node, ry=view, rz=robot_mode)
    time.sleep(1)
    
    ret = detect(node=node, **kwargs)
    moveh(node=node, ry='straight')
    return ret 
    

@exception_handler
def find(node, **kwargs):
    
    loc_name = kwargs.pop('inputs', None)
    if loc_name is None:
        raise Exception(f'inputs :{loc_name}')
    splits = loc_name.split('@')
    caption, loc = (splits[0], '@'.join(splits[1:])) if len(splits)>=2 else (loc_name,None)
    
    obj_names = [el.strip() for el in caption.split(',')]
    kwargs['obj_names'] = [el for el in obj_names if len(el)>0]
    # kwargs['loc'] = loc

    
    
    # views = kwargs.pop('views', ['straight'])    
    views = kwargs.pop('views', ['down'])    
    # modes = kwargs.pop('modes', [get_robot_mode(node=node),])
    # loc = kwargs.pop('loc', 'current_loc')
    once = kwargs.pop('once', True)
    
    def run(loc, views):
        ret = {'isdone': False}
        for view in views:
            ret = find_once(**kwargs, node=node, view=view, loc=loc)
            if ret['isdone']:
                return ret
        return ret
    
    ret = run(loc, views)
    if ret['isdone'] or once:
        return ret
    
    
    locs = list(RobotParam.env.keys())
    print(f'Recoginition failed. Try to find in {locs}')
    for loc in locs:
        ret = run(loc, views=['straight', 'down', 'up'])
        if ret['isdone']:
            return ret
    
    raise Exception(f'find {obj_names} failed ...')


@exception_handler
def find_arm(node, **kwargs):
    kwargs['detector'] = kwargs.get('detector', "groundedsam_grasp")
    kwargs['camera'] = kwargs.get('camera', "rs_raw")
    
    to_find_handle = 'handle' in kwargs.get('inputs', '')
    kwargs['dmin'] = kwargs.get('dmin', 20)
    kwargs['dmax'] = kwargs.get('dmax', 200 if to_find_handle else 400)
    
    if to_find_handle:
        kwargs['text_threshold'] = kwargs.pop('text_threshold', 0.1)
        kwargs['box_threshold'] = kwargs.pop('box_threshold', 0.1)
    
    return detect(node=node, **kwargs)



@exception_handler
def grasp_succeed_v1(node, **kwargs):
    inp = kwargs.get('inputs', "item")
    kwargs['inputs'] = inp
    kwargs['detector'] = kwargs.get('detector', "groundingdino")
    kwargs['camera'] = kwargs.get('camera', "rs_raw")
    kwargs['dmin'] = kwargs.get('dmin', 50)
    kwargs['dmax'] = kwargs.get('dmax', 300)
    kwargs['crop_roi'] = kwargs.get('crop_roi', [400, 350, 1000, 600])
    
    ret = detect(node=node, **kwargs)
    if not ret['isdone']:
        return ret
    
    obj_depth = ret['ins'][inp]['depths']['obj_median']
    ret['isdone'] = -100<obj_depth<20
    return ret

@exception_handler
def grasp_succeed(node, **kwargs):
    x0, y0, x1, y1 = kwargs.get('crop_roi', [650, 480, 710, 520])
    data = node.agents['rs_raw'].get()
    rgb, depth = data['rgb'], data['depth']
    
    #visualize
    rgb_out = show_box_on_rgb(rgb=rgb, box=[x0 , y0, x1, y1], thick=2)
    publish_image(node=node, rgb=rgb_out)
    
    #
    obj_depth = np.median(depth[y0:y1, x0:x1]) - 215
    return  {'isdone':-250<obj_depth<20, 'obj_depth': obj_depth}
    

def test_detector(node, data, show_mode='', device_mode='', camera=FIND_CONFIGS['camera'], detector='groundedsam', **kwargs):
    """Detect objects using camera data.

    Args:
        - node (CustomNode): The ROS node with camera and result agents.
        - data (dict): Task data with 'inputs' (format 'detect::obj_name').
        - show_mode (str, optional): Mode suffix for show agents. Defaults to ''.
        - device_mode (str, optional): Mode suffix for device agents. Defaults to ''.
        - camera (str, optional): Camera type from CONFIGS. Defaults to CONFIGS['camera'].
        - **kwargs: Additional keyword arguments (unused).

    Returns:
        - dict: Result with 'isdone' (bool), 'ins' (dict of object info), and 'head_state'.

    Raises:
        - KeyError: If agent data or 'inputs' format is invalid.
    """
    findresult_agent = node.agents[f'find_result{show_mode}']
    findresult_agent.do_log_info = False

    rgb_agent = node.agents[f"{DEVICE_CLIENT_CONFIGS[f'{camera}_rgb']['agent_name']}{device_mode}"]
    rgb = rgb_agent.rev_data['im']

    inputs = data['inputs'].lower().strip().replace(',', '.')
    objnames = [el.strip() for el in inputs.split('.') if el!='me'] if '.' in inputs else [inputs,]
    inputs = '.'.join(objnames)

    ins = detect_clients[detector].send({'rgb': rgb, 'min_mass': 500, 'max_ratio': 0.6, 'caption': inputs})
    print(data_info(ins.todict()))

    rgb_out = ins.visualize(rgb=rgb)
    for _ in range(10):
        findresult_agent.send(rgb_out)
    
    return {'isdone':True}





def test_normals():
    import cv2

    rgb_path = '/media/keti/workdir/projects/pyconnect/logs/ros/node/20250403132230435712/img/20250403132230988297@find_result.pub@returned_rgb.png'
    depth_path = '/media/keti/workdir/projects/pyconnect/logs/ros/node/20250403132230435712/img/20250403132230988297@find_result.pub@returned_depth.png'
    cam_params = [748.0117797851562, 747.496337890625, 637.5474243164062, 364.7451477050781]
    
    rgb = cv2.imread(rgb_path)[...,::-1]
    depth = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
    
    pred = find_client.send({'rgb':rgb, 'depth': depth, 'min_mass': 1000, 'max_ratio':0.6, 'caption': 'yellow cup'})
    normal_vector = pred.get_normalvector(depth=depth, cam_params=cam_params)
    print(f'Normal vector: {normal_vector}')

    cv2.imshow('viewer', pred.visualize_normalvectors(rgb=rgb, depth=depth, cam_params=cam_params, target_ind=0)[...,::-1])
    cv2.waitKey(30)
    pred.visualize3d(rgb=rgb, depth=depth, cam_params=cam_params, normal_vector=normal_vector)



    

def demo_find():
    from pyconnect.ros.custom_node import CustomNode
    from carerobotapp.configs.devices import DEVICE_CLIENT_REQUEST_CONFIGS
    from carerobotapp.configs.tasks import UTILS_NODE_CONFIGS
    from pyconnect.ros.utils import node_add_agents_from_configs
    from pyconnect.utils import data_info
    import numpy as np
    
    # create node with device clients/subsp
    node = CustomNode(name='find_demo')
    node = node_add_agents_from_configs(node=node, configs=DEVICE_CLIENT_REQUEST_CONFIGS)
    node = node_add_agents_from_configs(node=node, configs=UTILS_NODE_CONFIGS)
    node.spin(run_thread=True)

    # check all device connected
    
    while True:
        check_rev_data = [agent.connected for agent in node.agents.values() if agent.conn_type in ['sub', 'service_client']]
        if np.all(check_rev_data):
            break
        time.sleep(.05)
    print('All devices connected...')

    # run 
    ret = find(node=node, inputs='banana, green dish')
    print(data_info(ret))
    node.destroy_node()



            
if __name__ == '__main__':
    # demo_find()
    pass