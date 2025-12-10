from launch import LaunchDescription
from launch_ros.actions import Node 
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')
    pkg_path = FindPackageShare('simulation')  
    rosbot_xl_gazebo_pkg = FindPackageShare('rosbot_xl_gazebo')
    bringup_pkg = FindPackageShare('rosbot_xl_bringup')
    gz_launch_path = PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])
    # Path to the world file
    world_path = PathJoinSubstitution([pkg_path, 'worlds', 'dynamics_world.sdf'])

    plugin_path = PathJoinSubstitution([pkg_path, 'lib', 'simulation'])
    
    x = LaunchConfiguration('x', default='0.0')
    y = LaunchConfiguration('y', default='0.0')
    z = LaunchConfiguration('z', default='0.5')
    roll = LaunchConfiguration('roll', default='0.0')
    pitch = LaunchConfiguration('pitch', default='0.0')
    yaw = LaunchConfiguration('yaw', default='0.0')
    # Environment variables
    env_vars = [
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            PathJoinSubstitution([pkg_path, 'models'])
        ),
        SetEnvironmentVariable(
            'GZ_SIM_PLUGIN_PATH',
            PathJoinSubstitution([pkg_path, 'lib', 'simulation'])
        ),
    ]
     # Launch Gazebo
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={
            'gz_args': [world_path, ' -v 4'],
            'on_exit_shutdown': 'True'
        }.items(),
    )
    
    
    #Launch ROSbot XL 
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([rosbot_xl_gazebo_pkg, 'launch', 'spawn.launch.py'])
        ),
        launch_arguments={
            'mecanum': 'False',
            'use_sim': 'True',
            'lidar_model': 'slamtec_rplidar_s3',
            'camera_model': 'intel_realsense_d435',
            'simulation_engine': 'ignition-gazebo',
            'namespace': '',
            'x': x,
            'y': y,
            'z': z,
            'roll': roll,
            'pitch': pitch,
            'yaw': yaw,
        }.items(),
    )

    # ROSbot XL bringup
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_pkg, 'launch', 'bringup.launch.py'])
        ),
        launch_arguments={
            'mecanum': 'False',
            'use_sim': 'True',
            'simulation_engine': 'ignition-gazebo',
            'camera_model': 'intel_realsense_d435',
            'lidar_model': 'slamtec_rplidar_s3',
            'include_camera_mount': 'False',
            'namespace': '',
        }.items(),
    )
        # Original bridges
    bridges = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
        ],
        output='screen'
    )

    # Custom nodes
    controller = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'ros2', 'run', 'simulation', 'controller'],
        name='simulation_terminal',
        output='screen'
    )


    return LaunchDescription(
        env_vars + [           
            gz_sim,  
            spawn_robot,     
            bringup,
            bridges,
            controller,
        ]
    )
