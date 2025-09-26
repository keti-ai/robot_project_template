
from pathlib import Path
import os, numpy as np, cv2, glob, copy
from pyconnect.utils import str2dict, dict2str, run_parallel
from pyconnect.ros.utils import exception_handler


root_dir = Path(__file__).parent
test_dir = os.path.join(root_dir, 'test_images')


task2act = lambda task: task.split('--')[0]
task2agent = lambda node, task: node.agents[task2act(task)]   
get_attrs = lambda x, atrs: {el:getattr(x, el) for el in atrs}
set_atrrs = lambda x, adict: ([setattr(x,k,v) for k,v in adict.items() if hasattr(x, k)], x)[-1]
update_dict = lambda adict, x: (adict.update(x), adict)[-1] 


def url2hostport(url):
    ret = url.split(':')
    return [ret[0], int(ret[1])]

    
def agent_log_data(agent, data, msg_type='sent'):
    agent.log_msg(data=data, msg_type=msg_type)


def init_detect_client(detect_url):
    client_type, host, port = detect_url.split(':')
    if client_type=='tcp':
        from pyconnect.tcp_ip.client import TcpIpClient
        return TcpIpClient(host=host, port=int(port))
    elif client_type=='zmq':
        from pyconnect.zmq.client import ZmqClient
        return ZmqClient(host=host, port=int(port))
    else:
        NotImplementedError


def init_llm_client(name, cfg):
    if name=='llama':
        from pyconnect.llm.llama import LLamaClient
        client = LLamaClient(**cfg)
    else:
        NotImplementedError
    return client

state2liftprompt = lambda state: f'lift::{round(state["/elevation/state"]["current_position"])}\n' if '/elevation/state' in state else ''
state2gripprompt = lambda state: f'grip::{state["/gripper/state"]["motor_position"]}\n' if '/gripper/state' in state else ''
def state2armmoveprompt(state):
    agent_name = '/xarm/robot_states'
    if agent_name not in state:
        return ''
    
    x, y, z = np.load(state[agent_name]['pose'])[:3]
    return f'arm_move::{x:.2f},{y:.2f},{z:.2f}\n'

def state2imagepaths(state):
    return '\n'.join([f'{k}::{v}' for k,v in state.items() if 'image_raw' in k])

def get_actions_from_trajectory(trajectory=None):
    states = get_states_from_trajectory(trajectory=trajectory)
    plans = []
    for state in states:
        plan = ''
        plan += state2liftprompt(state=state)
        plan += state2gripprompt(state=state)
        plan += state2armmoveprompt(state=state)
        plan += state2imagepaths(state=state)

        plans.append(plan)

    return plans


n2colormap = lambda n: cv2.applyColorMap((np.arange(n) / n * 255).astype('uint8'), cv2.COLORMAP_JET)
normavector2islying = lambda normal, plan_normal: abs(np.sum(np.multiply(normal,  plan_normal))) > 0.5

def show_masks_on_rgb(rgb, masks, colors=None):
    if masks is None:
        return rgb
    if len(masks)==0:
        return rgb
    rgb = rgb if isinstance(rgb, np.ndarray) else rgb.detach().cpu().numpy()
    masks = [m if isinstance(m, np.ndarray) else m.detach().cpu().numpy() for m in masks]
    colors = n2colormap(len(masks)) if colors is None else colors
    out = rgb.copy()
    for i, (m, color) in enumerate(zip(masks, colors)):
        loc = np.where(m>0)
        out[loc] = 0.6*out[loc] + tuple((0.4*color).tolist())
        
        Y,X = loc
        # xc, yc = int(np.mean(X)), int(np.mean(Y))
        # out  = cv2.putText(out, f'{i}', (xc, yc), cv2.FONT_HERSHEY_COMPLEX, 0.4, (0,255,0), thickness=1)
    return out



def create_plane(size=10, step=1, noise_level=0.1):
    x = np.arange(-size, size, step)
    y = np.arange(-size, size, step)
    xx, yy = np.meshgrid(x, y)
    zz = np.zeros_like(xx) + np.random.normal(0, noise_level, xx.shape)
    points = np.vstack((xx.ravel(), yy.ravel(), zz.ravel())).T
    return points

def create_parabolic(size=10, step=1, noise_level=0.1):
    x = np.arange(-size, size, step)
    y = np.arange(-size, size, step)
    xx, yy = np.meshgrid(x, y)
    zz = 0.1 * (xx**2 + yy**2) + np.random.normal(0, noise_level, xx.shape)
    points = np.vstack((xx.ravel(), yy.ravel(), zz.ravel())).T
    return points

def calc_normalvector(points):
    centroid = np.mean(points, axis=0)
    centered_points = points - centroid
    cov_matrix = np.cov(centered_points, rowvar=False)
    _, _, vh = np.linalg.svd(cov_matrix)
    normal_vector = vh[-1]  # The last singular vector is the normal
    return normal_vector

def xyz2Ixy(x,y,z, cam_params, eps=1e-10):
    fx, fy, xc, yc = cam_params[:4]
    Ix =  np.divide(x, z + eps) * fx + xc
    Iy =  np.divide(y, z + eps) * fy + yc
    return int(Ix), int(Iy)

def Ixy2xyz(Ix, Iy, Z, cam_params):
    fx, fy, xc, yc = cam_params[:4]
    Ix, Iy = Ix - xc, Iy - yc
    return np.multiply(Ix, Z) / fx, np.multiply(Iy, Z) / fy, Z

def run_parallel_check(funcs):
    rets = run_parallel(funcs=funcs)
    return {'isdone': np.all([ret.get('isdone', True) for ret in rets]), 'rets': rets}

def exception_handler(func):
    def wrapper(*args, **kwargs):
        try:
            return func(*args, **kwargs)
        except Exception as e:
            return {'isdone': False, 'msg': f"'Exception in {func.__name__}': {e}"}
    return wrapper


def get_robot_mode(node=None, head_rz=None):
    if node is None and head_rz is None:
        return None
    
    if head_rz is None:
        head_state = node.agents['head_state'].get()
        if head_state is None:
            return None
        head_rz = head_state['current_rz']
    
    # arm_rz = head_rz['angle'][0]*180/np.pi
    head_position_dict = {-90: 'left', 0: 'front', 90:'right'}
    head_angles = np.array(list(head_position_dict.keys()))
    argmin = int(np.argmin(np.abs(head_angles-head_rz)))
    
    return head_position_dict[head_angles[argmin]]   

def get_env_specs(env_name, ENV):
    for k, v in ENV.items():
        if f'@{env_name}@'  in f'@{k}@':
            return copy.deepcopy(v)
    return {}

def get_closest_loc(node, ENV, threshold=600):
    ret = node.agents['mobile_pose'].get()
    if ret is None:
        return None
    x, y = ret['x'], ret['y']

    valid_locs = {k:[v['loc']['x']-x, v['loc']['y']-y]  for k, v in ENV.items() if 'loc' in v}
    dd = np.linalg.norm(np.array(list(valid_locs.values())), axis=-1)
    argmin = int(np.argmin(dd))
    if dd[argmin]>threshold:
        return None
    return list(valid_locs.keys())[argmin]

def warmup_cam(node, cam, ntimes=3):
    for _ in range(ntimes):
        node.agents[cam].get()
    return {'isdone':True}


def get_dtool_next_state(node, dtool):
    x,y,z,roll,pitch,yaw = node.agents['robot_pose'].get()['pose']
    dx,dy,dz = dtool
    
    Rx = [[1,0,0],
          [0,np.cos(roll),-np.sin(roll)],
          [0,np.sin(roll), np.cos(roll)]]
    Ry = [[np.cos(pitch),0,np.sin(pitch)],
          [0,1,0],
          [-np.sin(pitch),0,np.cos(pitch)]]
    Rz = [[np.cos(yaw),-np.sin(yaw),0],
          [np.sin(yaw), np.cos(yaw),0],
          [0,0,1]]
    
    R = np.dot(Rz, np.dot(Ry, Rx))
    dxw, dyw, dzw = R @ [dx,dy,dz]
    return (x+dxw, y+dyw, z+dzw, roll*180/np.pi, pitch*180/np.pi, yaw*180/np.pi)

def tool_dz_to_target_z(node, target_z):
    x,y,z,roll,pitch,yaw = node.agents['robot_pose'].get()['pose']
    
    # Rotation matrix from tool to world (Z-Y-X convention)
    Rx = [[1,0,0],
          [0,np.cos(roll),-np.sin(roll)],
          [0,np.sin(roll), np.cos(roll)]]
    Ry = [[np.cos(pitch),0,np.sin(pitch)],
          [0,1,0],
          [-np.sin(pitch),0,np.cos(pitch)]]
    Rz = [[np.cos(yaw),-np.sin(yaw),0],
          [np.sin(yaw), np.cos(yaw),0],
          [0,0,1]]
    R = np.dot(Rz, np.dot(Ry, Rx))
    
    # Tool's local z-axis in world frame
    z_axis = R[:,2]  # third column
    
    # Project needed world displacement onto tool z-axis
    dz_tool = (target_z - z) / z_axis[2]
    return dz_tool

       
def test():
    from pyconnect.utils import visualize_pointcloud, read_json
    import cv2, numpy as np

    rgb = cv2.imread(os.path.join(root_dir, 'test_images/rgb.png'))[...,::-1]
    depth = cv2.imread(os.path.join(root_dir, 'test_images/depth.png'), cv2.IMREAD_UNCHANGED)
    cam_params = [916.963, 916.676, 645.937, 347.56]

    data = read_json(os.path.join(root_dir, 'logs/instances/normalvector0.json'))
    points = np.array(data['points']).reshape(-1, 3)
    normal = -np.array(data['normal'])
    centroid = np.mean(points, axis=0)

    visualize_pointcloud(rgb=rgb, depth=depth, cam_params=cam_params, normal_point=centroid, normal_vector=normal)
    
    

if __name__=='__main__':

    aa = 1
    
    
    
