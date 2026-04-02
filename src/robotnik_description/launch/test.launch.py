from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
import shutil  # ÓÃÀ´¼ì²âÃüÁîÊÇ·ñ´æÔÚ

def generate_launch_description():
    # »ñÈ¡ robotnik_description °üÂ·¾¶
    robotnik_desc_pkg = get_package_share_directory('robotnik_description')

    # Æô¶¯ RB-Ficus ÃèÊö£¨Ê¹ÓÃ gazebo_ignition=true£©
    robot_desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robotnik_desc_pkg, 'launch', 'robot_description.launch.py')
        ),
        launch_arguments={
            'robot': 'rbficus',
            'gazebo_ignition': 'true'
        }.items()
    )

    # ×Ô¶¯¼ì²âÊ¹ÓÃ gz sim »¹ÊÇ gazebo
    if shutil.which("gz") and "sim" in os.popen("gz help").read():
        # ¼ì²âµ½ gz sim
        gazebo_cmd = ['gz', 'sim', '-v', '4', 'empty.sdf']
        print("[INFO] Ê¹ÓÃ Gazebo Ignition (gz sim)")
    elif shutil.which("gazebo"):
        # ¼ì²âµ½ gazebo
        gazebo_cmd = ['gazebo', '--verbose', 'empty.world']
        print("[INFO] Ê¹ÓÃ Gazebo Classic (gazebo)")
    else:
        raise RuntimeError("Î´¼ì²âµ½ Gazebo£¬ÇëÏÈ°²×° gz-harmonic/gz-garden »ò gazebo")

    gazebo = ExecuteProcess(
        cmd=gazebo_cmd,
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_desc_launch
    ])
