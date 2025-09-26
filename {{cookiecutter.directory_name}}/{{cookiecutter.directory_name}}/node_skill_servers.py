
from pyconnect.ros.node_skill_servers import run_skill_servers
from carerobotapp.configs.tasks import DEVICE_CLIENT_CONFIGS, SKILL_CONFIGS
from pydevice.cam.realsense import RSSensor


DIRECT_SENSORS={'rs_raw': RSSensor()}
DIRECT_SENSORS['rs_raw'].run(fps=10, run_thread=True, do_show=False)
# DIRECT_SENSORS = None

run_skill_servers(device_cfgs=DEVICE_CLIENT_CONFIGS, skill_cfgs=SKILL_CONFIGS, direct_sensors=DIRECT_SENSORS)