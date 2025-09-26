from pyconnect.ros.node_prompt import run_prompt_node, get_prompt_cfg
from carerobotapp.configs.tasks import PROMPT_CONFIGS

cfg = get_prompt_cfg(**PROMPT_CONFIGS)
run_prompt_node(cfg=cfg)