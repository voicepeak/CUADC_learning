"""catkin Python 包安装入口。

catkin_make 会读取这个文件，把 cuadc_multirotor_control_tutor Python 包注册到
ROS 的 Python 路径中，这样脚本入口可以 import 包内模块。
"""

from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

# generate_distutils_setup 会按 catkin 规则生成 setuptools 参数。
setup_args = generate_distutils_setup(
    packages=["cuadc_multirotor_control_tutor"],
    package_dir={"": "."},
)

# 执行标准 Python 包安装配置。
setup(**setup_args)
