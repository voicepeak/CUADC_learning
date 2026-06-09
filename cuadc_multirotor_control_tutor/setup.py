from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

setup_args = generate_distutils_setup(
    packages=["cuadc_multirotor_control_tutor"],
    package_dir={"": "."},
)

setup(**setup_args)
