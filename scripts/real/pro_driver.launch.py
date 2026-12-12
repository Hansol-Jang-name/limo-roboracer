# LIMO Pro 드라이버 (로봇 호스트에서 실행, 로봇 파일은 건드리지 않음)
# 조교 wego/teleop_launch.py 가 범용 limo_base 를 띄우면 Ackermann 모드에서 odom 이 안 나온다
# ("Invalid motion mode" 50 Hz 반복, 2026-12-02). → Ackermann 전용 limo_ackerman_base 로 같은 구성을 띄운다(카메라 제외).
#   export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash
#   ros2 launch ~/Documents/limo-roboracer/scripts/real/pro_driver.launch.py [port_name:=ttyTHS1] [lidar_port:=/dev/ttyUSB0]
# 포트 자동 선택: 로봇마다 udev 바로가기가 없을 수 있다(2026-12-12 로봇은 /dev/ttylimo 가 없어 모터보드를 못 열고
# /odom·/limo_status 가 안 나왔다) → 모터보드 ttylimo 없으면 ttyTHS1, 라이다 /dev/ydlidar 없으면 /dev/ttyUSB* 첫 번째.
import glob
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def inc(pkg, f, args=None):
    return IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare(pkg), 'launch', f]),
                                    launch_arguments=(args or {}).items())


def motor_port():
    for p in ('ttylimo', 'ttyTHS1'):
        if os.path.exists('/dev/' + p):
            return p
    return 'ttylimo'


def lidar_port():
    if os.path.exists('/dev/ydlidar'):
        return '/dev/ydlidar'
    usb = sorted(glob.glob('/dev/ttyUSB*'))
    return usb[0] if usb else '/dev/ydlidar'


def lidar(context):
    port = LaunchConfiguration('lidar_port').perform(context)
    out = [LogInfo(msg=f'[pro_driver] 모터보드 포트 /dev/{LaunchConfiguration("port_name").perform(context)}, 라이다 포트 {port}')]
    if port == '/dev/ydlidar':
        return out + [inc('ydlidar_ros2_driver', 'ydlidar.launch.py')]
    # 바로가기가 없는 로봇: 패키지 기본 설정을 복사해 port 만 바꾼 임시 파일(로봇 파일은 그대로)
    from ament_index_python.packages import get_package_share_directory
    src = os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'params', 'ydlidar.yaml')
    txt = open(src).read().replace('/dev/ydlidar', port)
    fd, tmp = tempfile.mkstemp(prefix='limo_race_ydlidar_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(txt)
    return out + [inc('ydlidar_ros2_driver', 'ydlidar.launch.py', {'params_file': tmp})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port_name', default_value=motor_port()),
        DeclareLaunchArgument('lidar_port', default_value=lidar_port()),
        inc('limo_description', 'load_urdf.launch.py'),
        inc('limo_base', 'limo_base_ackerman.launch.py', {'port_name': LaunchConfiguration('port_name')}),
        OpaqueFunction(function=lidar),
        inc('robot_localization', 'limo_ekf_launch.py'),
    ])
