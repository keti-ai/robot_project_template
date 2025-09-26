from pyconnect.ros.node_taskmanager import run_task_manager_node
from pyconnect.utils import parse_keys_values, path2module
from pyconnect.ros.node_prompt import get_prompt_cfg
from pyconnect.ros.get_configs import get_prompt_cfg, get_observation_cfg 
from carerobotapp.configs.tasks import PROMPT_CONFIGS, SKILL_CONFIGS, DEVICE_CLIENT_CONFIGS, OBSERVATION_NODE_CONFIGS, LLM_SERVES
from carerobotapp.configs.guide import GUIDE





"""Main entry point to initialize and run the ManagerNode."""
prompt_cfg = get_prompt_cfg(**PROMPT_CONFIGS)
observe_cfg = get_observation_cfg(**OBSERVATION_NODE_CONFIGS)
llm_cfg = LLM_SERVES['llama']
llm_cfg['name'] = 'llama'
run_task_manager_node(prompt_cfg=prompt_cfg, observe_cfg=observe_cfg, llm_cfg=llm_cfg, llm_guide=GUIDE,  skill_cfgs=SKILL_CONFIGS, device_cfgs=DEVICE_CLIENT_CONFIGS)