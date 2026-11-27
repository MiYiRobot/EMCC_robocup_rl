"""Package containing task implementations for various robotic environments."""

import os
import toml

from isaaclab_tasks.utils import import_packages

##
# Register Gym environments.
##


# The blacklist is used to prevent importing configs from sub-packages
_BLACKLIST_PKGS = ["utils"]  # 黑名单：自动导入任务包时，跳过名为 utils 的子包
# Import all configs in this package
import_packages(__name__, _BLACKLIST_PKGS) # name通常是当前包名，import_packages大概是从 bipedal_locomotion.tasks 下面递归寻找并导入各个 Python 子包，同时跳过 utils
