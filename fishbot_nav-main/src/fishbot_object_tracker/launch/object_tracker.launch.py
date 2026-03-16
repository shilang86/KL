import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    fishbot_object_tracker_dir = get_package_share_directory('fishbot_object_tracker')
    
    object_tracker_node = launch_ros.actions.Node(
        package='fishbot_object_tracker',
        executable='object_tracker_node',
        name='object_tracker_node',
        output='screen',
        parameters=[
            {'target_distance_threshold': 0.5},
            {'target_angle_threshold': 0.2},
            {'max_detection_distance': 3.0},
            {'min_detection_distance': 0.3}
        ]
    )
    
    return launch.LaunchDescription([
        object_tracker_node
    ])
