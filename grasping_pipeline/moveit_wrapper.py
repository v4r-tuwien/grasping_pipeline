# Select which moveit interface implementation to use.
# This does not change any moveit configurations, only the client used to interface with movegroup
#
# moveit_commander is a ros2 port of the original ros1 moveit_commander
# pymoveit2 is the recommended community client interface for moveit2
#

# from grasping_pipeline.moveit_wrapper_pymoveit2 import MoveitWrapper
from grasping_pipeline.moveit_wrapper_moveit_commander import MoveitWrapper
