import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    pkg = get_package_share_directory('robot_arm_webots')

    webots = WebotsLauncher(world=os.path.join(pkg, 'worlds', 'robot_arm.wbt'))

    driver = WebotsController(
        robot_name='robot_arm',
        parameters=[{'robot_description': os.path.join(pkg, 'resource', 'robot_arm_driver.urdf')}],
        respawn=True,
    )

    return LaunchDescription([
        webots,
        driver,
        RegisterEventHandler(OnProcessExit(target_action=webots,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
