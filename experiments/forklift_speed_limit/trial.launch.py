from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
def generate_launch_description():
    src=Path(get_package_share_directory('sorting_vision'))/'launch/integrated_factory.launch.py'
    return LaunchDescription([
        SetLaunchConfiguration('merge_speed_limits','true'),
        SetLaunchConfiguration('safety','false'),
        # probe.py publishes the load limit itself; start load.launch.py separately for --external-load.
        SetLaunchConfiguration('load','false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(src)),
            launch_arguments={'with_person':'false','headless':'true','pedestal_collision':'false'}.items())
    ])
