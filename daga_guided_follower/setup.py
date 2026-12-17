from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=['daga_guided_follower'], package_dir={'': 'src'}))
