"""Launch passive estimators in the existing gps_denied_nav package."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    path = os.path.abspath(os.path.expanduser(LaunchConfiguration('map_dir').perform(context)))
    if mode == 'survey' and os.path.exists(os.path.join(path,'index.txt')):
        raise RuntimeError('Survey already exists. Use another map_dir.')
    if mode == 'test' and (not os.path.isfile(os.path.join(path,'index.txt')) or
                           not os.path.getsize(os.path.join(path,'index.txt'))):
        raise RuntimeError('No reference views. Use mode:=survey first.')
    def node(exe, **params):
        return Node(package='gps_denied_nav', executable=exe, output='screen',
                    parameters=[params] if params else [])
    base='/world/baylands/model/rc_cessna_camera_0/link/base_link/sensor/'
    imu=base+'imu_sensor/imu'
    pressure=base+'air_pressure_sensor/air_pressure'
    actions=[]
    if LaunchConfiguration('bridge').perform(context)=='true':
        actions.append(Node(package='ros_gz_bridge',executable='parameter_bridge',
            output='screen',arguments=[
              '/cessna/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
              imu+'@sensor_msgs/msg/Imu[gz.msgs.IMU',
              pressure+'@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure'],
            remappings=[(imu,'/nav/imu'),(pressure,'/nav/pressure')]))
    import json
    with open(LaunchConfiguration('spawn_file').perform(context)) as f:
        spawn=json.load(f)
    actions.extend([node('visual_odometry'),node('sensor_fusion',
        start_x=float(spawn['east_m']),start_y=float(spawn['north_m']))])
    if LaunchConfiguration('baseline').perform(context)=='true':
        actions.append(Node(package='gps_denied_nav',executable='gpsdeniednav',output='screen',
            remappings=[('/world/default/model/rc_cessna_0/link/base_link/sensor/imu_sensor/imu','/nav/imu'),
                        (imu,'/nav/imu')]))
    if mode!='local':
        actions.append(node('terrain_matching',survey=(mode=='survey'), map_dir=path))
    if LaunchConfiguration('evaluate').perform(context)=='true' or mode=='survey':
        actions.append(node('truth_reader'))
    if LaunchConfiguration('evaluate').perform(context)=='true':
        actions.append(node('evaluation'))
    return actions

def generate_launch_description():
    from pathlib import Path
    relative=Path('missions/baylands_01/.plan_spawn.json')
    profile=next((d/relative for d in Path(__file__).resolve().parents
                  if (d/relative).is_file()), Path.cwd()/relative)
    return LaunchDescription([
        DeclareLaunchArgument('spawn_file',default_value=str(profile)),
        DeclareLaunchArgument('mode',default_value='local',choices=['local','survey','test']),
        DeclareLaunchArgument('map_dir',default_value=os.path.expanduser('~/Desktop/gps-denied_sim/maps/baylands')),
        DeclareLaunchArgument('baseline',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('bridge',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('evaluate',default_value='true',choices=['true','false']),
        SetEnvironmentVariable('GZ_PARTITION',os.environ.get('GZ_PARTITION') or 'gps_denied_sim_debug'),
        OpaqueFunction(function=start)])
