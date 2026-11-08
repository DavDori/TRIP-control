import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
   config = os.path.join(
      get_package_share_directory('trip_control'),
      'config',
      'differential_model_real.yaml',
      )

   return LaunchDescription([
      Node(
        package='trip_control',
        executable='trip_ctrl',
        name='trip_ctrl',
        output="screen",
        parameters=[config]
      )
   ])
