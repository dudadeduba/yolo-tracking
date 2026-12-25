"""Camera, localization and planning only. Flight control has a separate lifecycle."""
import os
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE=Path(__file__).resolve().parent


def build(context):
    mode=LaunchConfiguration('mode').perform(context)
    ev=mode in ('ev-check','ev-preflight')
    nav=mode=='navigation'
    track=mode=='tracking'
    full=mode in ('full','shadow')
    if mode!='simulation' and mode!='preview' and (os.getenv('ROS_DOMAIN_ID')!='93' or os.getenv('ROS_LOCALHOST_ONLY')!='1'):
        raise RuntimeError('Launch full through board.sh stack full')
    if mode=='simulation' and (os.getenv('ROS_DOMAIN_ID') not in ('91','92') or os.getenv('ROS_LOCALHOST_ONLY')!='1'):
        raise RuntimeError('Use the isolated simulation runner')
    planning=full or track or mode=='simulation'
    root=Path.home()/'d435i_vins_px4_uav'
    processes=[]

    def start(name,args):
        processes.append(ExecuteProcess(cmd=list(map(str,args)),name=name,output='screen',
                                        on_exit=[Shutdown(reason=name+' exited')]))

    if full or nav or ev or mode in ('vision','vins'):
        sys.path.insert(0,str(HERE))
        from start_joint import CONFIG,local_config,existing,camera_command
        import yaml
        if existing():
            raise RuntimeError('Camera or VINS already running. Use preview for existing streams.')
        settings=yaml.safe_load((HERE/'d435i_joint.yaml').read_text())
        if full or nav:
            settings.update({'pointcloud.enable':True,'pointcloud.stream_filter':3,
                         'pointcloud.stream_index_filter':1,'pointcloud.allow_no_texture_points':True})
        start('camera',camera_command(settings))
        if mode=='vision':
            start('meter',[sys.executable,'-u',HERE/'observe.py'])
            return processes
        cfg=local_config(CONFIG,Path.cwd()/'calibration')
        # VINS consumes IMU and stereo only after the emitter has been checked.
        start('vins',['bash',HERE/'start_vins.sh',cfg])
        if mode=='vins':
            start('meter',[sys.executable,'-u',HERE/'observe.py'])
            return processes
        start('body_tf',['ros2','run','vins_px4_bridge','vins_px4_odometry_bridge',
              '--ros-args','--params-file',root/'IARC_dev/ros2_ws/src/vins_px4_bridge/config/vins_px4_bridge.yaml',
              '-p','publish_to_px4:='+('true' if ev or nav else 'false'),
              '-p','px4_visual_odom_topic:=/tracking/vision_input'])
        if ev or mode=='shadow':
            start('ground',['bash',HERE/'px4_readonly.sh',mode])
        if ev or nav:
            return processes
    if full or track:
        start('world_cloud',['ros2','launch','ego_cloud_bridge','ego_cloud_bridge.launch.py'])
    follow=HERE/'follow_node.py'
    if not follow.exists():
        follow=HERE.parents[1]/'px4_rgbd_follow_v2/follow_node.py'
    args=[sys.executable,'-u',follow]
    if planning:
        share=Path(get_package_share_directory('ego_planner'))
        if mode!='simulation' and (HERE/'guarded').resolve() not in share.resolve().parents:
            raise RuntimeError('Build and source the guarded EGO overlay first')
        launch=PythonLaunchDescriptionSource(str(share/'launch/real_run.launch.py'))
        planner=launch.get_launch_description(context).entities
        processes.extend(planner)
        args+=['--ros-args','-p','monitor_ego:=true','-r','/tracking/goal_preview:=/goal_pose']
    start('follow',args)
    if mode!='simulation':
        start('meter',[sys.executable,'-u',HERE/'observe.py'])
    return processes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='preview',
        choices=['navigation','tracking','preview','full','simulation','vision','vins','shadow','ev-check','ev-preflight']),OpaqueFunction(function=build)])
