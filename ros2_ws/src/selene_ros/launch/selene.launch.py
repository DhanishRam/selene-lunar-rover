from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(get_package_share_directory('selene_ros'))
    urdf = (root/'urdf/selene.urdf').read_text()
    args = dict(simulator='true',rviz='false',dem='',start_x='2.0',start_y='12.0',speed='0.42',seed='5100',fault='none')
    def arg(key, cls):
        return ParameterValue(LaunchConfiguration(key),value_type=cls)

    def rover(exe, params=None, **kwargs):
        return Node(package='selene_ros',executable=exe,output='screen',
                    parameters=[{'use_sim_time':True,**(params or {})}],**kwargs)
    return LaunchDescription([
        *(DeclareLaunchArgument(key,default_value=default) for key,default in args.items()),
        rover('simulator',{'dem':arg('dem',str),'start_x':arg('start_x',float),
                           'start_y':arg('start_y',float),'seed':arg('seed',int),'fault':arg('fault',str)},
              condition=IfCondition(LaunchConfiguration('simulator'))),
        rover('supervisor'),rover('estimator'),rover('mission',{'speed':arg('speed',float),'fault':arg('fault',str)}),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'use_sim_time':True,'robot_description':ParameterValue(urdf,value_type=str)}],
             remappings=[('joint_states','/selene/joint_states')]),
        Node(package='rviz2',executable='rviz2',arguments=['-d', str(root/'config/selene.rviz')],
             parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz')))
    ])
