
from carerobotapp.configs.domain_comon import *



RobotParam.elev_home={
    'front': 450,
        'left': 450,
        'right': 450,
}


MOBILE_HEIGHT=435
ME = 'table@living room'
ENV = {
    'living room':{
        'desk': {
            'label': 'desk',
            'default_mode': 'right',
            'height': 718-MOBILE_HEIGHT,
            # 'placepose': [150, 650, 350, 30],
            'loc':{'x':1570, 'y':-1775, 'theta': 0},
            'dforward': 300,
            'dshift': -250
            },
        'table': {
            'label': 'table',
            'default_mode': 'left',
            'height': 463-MOBILE_HEIGHT,
            # 'placepose': [150, -650, 50, 30],
            'loc':{'x':1422, 'y':-1380, 'theta': 90},
            'dforward': 300,
            'dshift': -250
            },
        'drawer': {
            'label': 'drawer',
            'handle': 'white handle',
            'default_mode': 'left',
            'height': 560-MOBILE_HEIGHT,
            # 'placepose': [150, 650, 350, 30],
            'loc':{'x':1570, 'y':-1169, 'theta': 0},
            'dforward': 100,
            'dshift': -200
            },
        },
    'kitchen': {
        'shelf':{
            'label': 'shelf',
            'default_mode': 'right',
            'height': 788-MOBILE_HEIGHT,
            # 'placepose': [150, 650, 350, 30],
            'loc':{'x':1016, 'y':-1840, 'theta': -90},
            'dforward': 300,
            'dshift': -250
        },
    },
    
}
env0 = {f"{k1}@{k}": v1 for k, v in ENV.items() for k1, v1 in v.items()}
env1 = {f"{k} {k1}": v1 for k, v in ENV.items() for k1, v1 in v.items()}
env0.update(env1)
ENV = env0