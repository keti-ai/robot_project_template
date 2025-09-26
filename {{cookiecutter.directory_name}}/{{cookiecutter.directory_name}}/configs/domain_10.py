
import math, numpy as np
from types import MappingProxyType
from configs.devices import *

GRIP_WIDTH_RANGE = [0, 1000]
LIFT_RANGE = [0, 800]
HEAD_RY_RANGE = [-50, 10]
DMOVE_RANGE = [-400., 400.]
WRIST_DIAMETER = 120 #mm

# MODE, DEVICE_MODE, SHOW_MODE = '', '', ''
ARM_IP = '192.168.1.233'
# CALIB_OFFSET = (20, 20, 10) #mm
# CALIB_OFFSET = (20, 15, 60) #mm
CALIB_OFFSET = (0,0,0)#(30, 0, 8) #mm
USE_LIFT = True
USE_GRIP = True
OBJECT_LYING = None # None if don't want to fix value
PROMPT2 = 'plan' # ['plan', 'plan_only', 'openpi', 'openpi_value_only']
ROBOT2IMAGE_COOR = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
IMAGE2ROBOT_COOR = np.linalg.inv(ROBOT2IMAGE_COOR)
LOG_SUB_LIST = ['head_rgb', 'head_depth', 'head_caminfo', # None if not logging
                'gemini_rgb', 'gemini_depth', 'gemini_caminfo',
                'robot_pose', 'lm_state', 'head_state', 
                'grip_state','viewer_rgb'
                ]
# DO_LOG_SUB = False
# DO_LOG_VIEWER = True
# NEED_VERIFY = False
ARM_WORKSPACE = {
    'x': [-50, 50],
    'y': [-900,900],
    'z': [-400, 1000]
}
ARM_MOVETOOL_RANGE={
    'dx': [-250, 250],
    'dy': [-250, 250],
    'dz': [-200, 500]
}

LLM_SERVES ={
    'llama': {
        'url':'192.168.1.18:11535',#'192.168.1.18:9090',
        'text_model':'llama3.2', #'llama3.2', 'exaone3.5'
        'vision_model': 'gemma3', # 'llama3.2-vision'
        }
}


DETECTOR_SERVERS={
    'groundedsam': f'tcp:192.168.1.18:8801',
    'instance_grasp': f'tcp:192.168.1.18:8802',
    'groundingdino': f'tcp:192.168.1.18:8803',
    'fastsam': f'tcp:192.168.1.18:8804',
    'vlms': f'tcp:192.168.1.18:8805',
}

# DETECTOR_SERVERS={
#     'groundedsam': f'tcp:10.252.205.103:8801',
#     'instance_grasp': f'tcp:10.252.205.103:8802',
#     'groundingdino': f'tcp:10.252.205.103:8803',
#     'fastsam': f'tcp:10.252.205.103:8804',
#     'openpi': f'tcp:10.252.205.103:8809',
# }


FIND_CONFIGS = {
    'detector': 'groundingdino',#'groundedsam',
    'camera': 'head',
    'head_angles': [-25,],#[0,-40],
    'params':{'min_mass': 500, 'max_ratio': 0.6, 'box_threshold': 0.45, 'text_threshold':0.45},
    'need_verify': False,
    'plan_normal_vectors': {-25: [0.05003636,-0.83385434,-0.54971202]}
}

FIND2_CONFIGS = {
    'detector': 'groundedsam',
    'camera': 'dabai',
    'params':{'min_mass': 2000},
}

TRACK_CONFIGS = {
    'detector': 'tracker',
    'camera': 'dabai',
    'params':{'min_mass': 1000},
}

APPROACH_CONFIGS={
    'liftup_z': 60,
    'approach_d':100, 
    'dz_range': [-210, 60],
    'last_joint_len': 200,
    'lying_wrist_angle': 80,
    'not_lying_wrist_angle': 15,
    # 'obj_lying_move_angle': -110, # 90 degree at ready + 20 degree titled
    # 'obj_lying_dmove_z': 60,
    'move_step': [20, 20, 50], 
    'target_center': [820,500],#[800, 500],
    'target_thresh': [10,10], # px
    'target_y': 780,
    'target_y_thresh': 15, 
    'not_move': False,
}
APPROACH_CONFIGS = MappingProxyType(APPROACH_CONFIGS)

# Calibration

CALIB_PARAMS={
    "link2base_robot": [
        [1.0, 0.0, 0.0, -105.5],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 930.99],
        [0.0, 0.0, 0.0, 1.0]
    ],
    "base2LMbase_robot": [
        [1.0, 0.0, 0.0, 141.5 +50], #141.5 + 50
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 115.0],
        [0.0, 0.0, 0.0, 1.0]
    ],

    "error_linear":        [        
        [            2.750894319799141,            68.26712935124196        ],
        [            -3.1691505231495567,            -80.3436665905896        ],
        [            4.0320241669357655,            101.12898153944296        ]    ], 

    "error_linear_front": [
        [            0.3612358456413022,            9.946271171195061        ],
        [            -3.156876404871707,            -80.59071074728587        ],
        [            3.1066763718470645,            78.93732902831597        ]    ],

    "error_linear_left": [
        [            -0.54215416704738,            -12.926453234105768        ],
        [            -3.268888047226952,            -81.58908652873343        ],
        [            5.146003702521595,            128.21496101028282        ]    ],
    
    "error_linear_right": [
        [            2.750894319799141,            68.26712935124196        ],
        [            -3.1691505231495567,            -80.3436665905896        ],
        [            4.0320241669357655,            101.12898153944296        ]    ],    
    "T_1": [32, -75.13, 60.9],
    "T_2": [0, 0, 28],
    "tune_xyz": [0,50,0],
    "init_angle": True,
    'fx' : 746.1448364257812,
    'ppx':629.9429931640625,
    'fy':746.0178833007812,
    'ppy':356.381591796875,
    'lm_max_value':935
}

r4 = -110 # -180
class RobotParam:
    spin_time: float = 0.05     # ROS2 루프문 대기시간
    # elev_home: float = 300#CALIB_PARAMS['base2LMbase_robot'][2][3]#108.0    # 리프트 홈위치
    elev_home = {
        'front': 450,
        'left': 450,
        'right': 450,
    }
    elev_give = 300
    elev_range = [CALIB_PARAMS['base2LMbase_robot'][2][3], 650]
    arm_home = {
        'front': [math.radians(el) for el in [0, 15, 0,15, -180, 0, -90]],
        'left': [math.radians(el) for el in [-90, 15, 0,15, -180, 0, -90]],
        'right': [math.radians(el) for el in [90, 15, 0,15, -180, 0, -90]]
    }
    # arm_home: list = [math.radians(90.0),math.radians(15.0),0.0,math.radians(15.0),math.radians(-180.0),0.0,math.radians(-90.0)]   # 조인트좌표계 로봇 홈자세
    # arm_home: list = [math.radians(90.0),0.0,0.0,0.0,0.0,0.0,math.radians(90.0)]   # 조인트좌표계 로봇 홈자세
    # arm_ready: list = [math.radians(90.0),math.radians(15.0),0.0,math.radians(15.0),math.radians(-180.0),math.radians(90.0),math.radians(-90.0)]    #조인트좌표계 로봇 준비자세
    arm_ready = {
        'front': [math.radians(el) for el in [0, 15, 0,15, -180, 90, -90]],
        'left': [math.radians(el) for el in [-90, 15, 0,15, -180, 90, -90]],
        'right': [math.radians(el) for el in [90, 15, 0,15, -180, 90, -90]]
    }
    arm_fold = {
        'front': [math.radians(el) for el in [90, 0, 20, 12, -40, 97, -100]],
        'left': [math.radians(el) for el in [ 0,-14,-25,8,-42,93,-107]],
        'right': [math.radians(el) for el in [0,0,28,12,-315,78,-85]]  
    }
    arm_unfold = {
        'front': [math.radians(el) for el in [0,-26.3, 18.8,1.5, -160.5, 62.2, -90]],
        'left': [math.radians(el) for el in [-90, -14, 11, 11, -163,20, -96]],
        'right': [math.radians(el) for el in [90,-14,12,11,-162,21,-96]]
    }
    arm_topick = {
        'front': [math.radians(el) for el in [0,-22, 50,30, -54, 110, -140]],
        'left': [math.radians(el) for el in [-90,-16, 18, 21, -115, 75, -116]],
        'right': [math.radians(el) for el in [90,-42, -5, 0, -130, 55, -125]]
    }
    arm_give = {
        'front': arm_unfold['front'],
        'left': [math.radians(el) for el in [0,-20, -20,20, -120, 70, -120]],
        'right': [math.radians(el) for el in [90,-20, -20,20, -120, 70, -120]],
    }
    arm_z_range = {
        'front': [0, 150],
        'left': [0,350],
        'right': [0,350],
    }
    arm_afterpnp = {
        'front': {'x':300, 'y':0},
        'left': {'x':40, 'y':-280}, 
        'right': {'x':40, 'y':280}, 
    }
    arm_lying_approach_pose = {
        'right': [math.radians(el) for el in [90.,30.,  0,   87.,  0.,  57.,  -90]],
        'left' : [math.radians(el) for el in [-90.,30.,  0,   87.,  0.,  57.,  -90]], 
    }
    # arm_ready: list = [math.radians(90.0),math.radians(15.0),0.0,math.radians(15.0),0.0,math.radians(-90.0),math.radians(90.0)]    #조인트좌표계 로봇 준비자세
    arm_giving: list = [math.radians(130.0),math.radians(15.0),0.0,math.radians(15.0),0.0,math.radians(-90.0),math.radians(-90.0)]
    arm_place_liftup = 100
    arm_base_x = CALIB_PARAMS['base2LMbase_robot'][0][3]
    j_arm_speed: float = 0.8#0.6    # 조인트좌표계 로봇 속도
    j_arm_accel: float = 12.#10.0   # 조인트좌표계 로봇 가속도
    l_arm_speed: float = 250.#200.0      # 베이스좌표계 로봇 속도
    l_arm_accel: float = 1200.#1000.0     # 베이스좌표계 로봇 가속도
    tool_radius: float = 50.0       # 로봇 툴 반지름
    tool_length: float = 260#230. #180.0    # 로봇 툴팁 길이
    grip_open: int = 1000       # 그리퍼 오픈 상태 퍼센트
    grip_close: int = 0     #그리퍼 닫음 상태 퍼샌트
    grip_max_force: int = 100   # 그리퍼 최대힘
    grip_min_force: int = 50    # 그리퍼 최소힘
    # ready_pose = np.array([3.0059039e+02,  6.2599295e-01,  2.6798953e+02,  1.5738318e+00, -1.8075820e-02,  1.5508949e+00])
    ready_pose = [300, 0, 268]
    head_rz = {'front':0, 'left': -80, 'right':80}
    head_ry = {'up': 10, 'straight': -15, 'down': -50}
    approach_wrist_angle = 45

ENV = {
    'living_room':{
        'desk': {
            'label': 'desk',
            'default_mode': 'right',
            'height': 285,
            'placepose': [0, 800, 350, 30],
            'loc':{'x':1570, 'y':-1775, 'theta': 0},
            'dforward': 450,
            'dshift': -250
            },
        'table': {
            'label': 'table',
            'default_mode': 'left',
            'height': 285,
            'placepose': [0, -700, 50, 30],
            'loc':{'x':1422, 'y':-1380, 'theta': 90},
            'dforward': 300,
            'dshift': -250
            },
        },
    'kitchen': {
        'shelf':{
            'label': 'shelf',
            'default_mode': 'right',
            'height': 350,
            'placepose': [0, 800, 350, 30],
            'dforward': 300,
            'dshift': -250
        },
    },
    
}

ENV = {f"{k1}@{k}": v1 for k, v in ENV.items() for k1, v1 in v.items()}

