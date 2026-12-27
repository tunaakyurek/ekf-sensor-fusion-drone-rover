from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

setup(**generate_distutils_setup(packages=["px4_gazebo_sim"], package_dir={"": "src"}))
