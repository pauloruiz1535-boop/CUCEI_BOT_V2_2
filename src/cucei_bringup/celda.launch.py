import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def start(ctx):
    from importlib.util import spec_from_file_location,module_from_spec
    pkg=Path(share('cucei_bringup')); desc=Path(share('cucei_description'))
    spec=spec_from_file_location('escena',pkg/'escena.py'); scene=module_from_spec(spec); spec.loader.exec_module(scene)
    val=lambda s: LaunchConfiguration(s).perform(ctx)
    n=int(val('cantidad')); world=scene.make_world(desc/'mundo.sdf.xacro',n,int(val('semilla')))
    import shutil
    out=Path(val('salida')); out.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(world,out/'escena_inicial.sdf')
    robot=xacro.process_file(str(desc/'brazo.urdf.xacro')).toxml()
    def node(p,e,args=None,params=None):
        return Node(package=p,executable=e,arguments=args or [],parameters=[{'use_sim_time':True,**(params or {})}],output='screen')
    bridge=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/camara/imagen@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camara/info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/acople/orden@std_msgs/msg/String]ignition.msgs.StringMsg',
            '/acople/estado@std_msgs/msg/String[ignition.msgs.StringMsg']
    # Fortress versions may default to <image topic>/camera_info.
    bridge.append('/camara/imagen/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo')
    bridge.append('/camara/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo')
    actions=[SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH',get_package_prefix('cucei_description')+'/lib:'+get_package_prefix('gz_ros2_control')+'/lib:'+os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','')),
        ExecuteProcess(cmd=['ign','gazebo','-r',world],output='screen'),
        node('robot_state_publisher','robot_state_publisher',params={'robot_description':robot}),
        node('ros_gz_sim','create',['-name','cucei_bot','-topic','robot_description','-world','celda']),
        node('tf2_ros','static_transform_publisher',['0.585','0','1.05','0.7071067812','-0.7071067812','0','0','base_link','camara_optica']),
        node('ros_gz_bridge','parameter_bridge',bridge+['--ros-args','-r','/camara/imagen/camera_info:=/camara/info','-r','/camara/camera_info:=/camara/info']),
        node('controller_manager','spawner',['joint_state_broadcaster','--controller-manager-timeout','90']),
        node('controller_manager','spawner',['brazo','--controller-manager-timeout','90']),
        node('controller_manager','spawner',['garra','--controller-manager-timeout','90']),
        node('cucei_vision','vision.py',params={'metodo':val('metodo')}),
        node('rviz2','rviz2',['-d',str(pkg/'celda.rviz')]),
        node('cucei_task','tarea.py',params={'cantidad':n,'salida':val('salida'),'velocidad':float(val('velocidad'))})]
    return actions

def generate_launch_description():
    defaults={'cantidad':'3','semilla':'42','metodo':'ia','velocidad':'0.85','salida':str(Path.cwd()/'evidencia')}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])
