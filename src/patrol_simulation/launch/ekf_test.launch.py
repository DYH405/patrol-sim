# =============================================================================
# M3 EKF 链路验证用 launch（与 gazebo_test.launch.py 同构，只多一个 EKF 节点）
#
# 与 gazebo_test.launch.py 的唯一区别：xacro 解析时显式传 publish_odom_tf:=false，
# 让差速插件停止发布 odom -> base_footprint，把这条 TF 的发布权交给 EKF。
#
# 为什么必须成对：插件和 EKF 同时发同一条 TF 边，RViz 里车身会来回抽。
# 为什么单独开这个文件而不是改 gazebo_test：批量实验的 AMCL 依赖插件发的这条
# TF，gazebo_test.launch.py 保持原样（不传该参数 -> 默认 true），基线不受影响。
#
# 验证思路是"减法"：先注释掉 ekf_node 只起其余部分，此时
# tf2_echo odom base_footprint 应当完全查不到该 TF —— 这直接证明
# publish_odom_tf:=false 透传成功；再把 ekf_node 放回来，TF 恢复 = EKF 接管成功。
# =============================================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown, TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_simulation')

    model_path = os.path.join(pkg_share, 'urdf', 'model.xacro')
    world_path = os.path.join(pkg_share, 'worlds', 'robocup_home.world')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')

    # 与 gazebo_test 的唯一差异：末尾追加 publish_odom_tf:=false。
    # 'xacro ' 后面那个空格不能删，拼接后才是一条合法命令。
    # 注意这里经 get_package_share_directory 读的是 install/share 下的 model.xacro；
    # 本工作区按 --symlink-install 构建（见 HANDOFF.md 的记录），该副本是指向 src 的符号链接，
    # 故改完 src 重启 Gazebo 即生效；若改用普通 colcon build，install 里是拷贝，必须重新构建才生效。
    robot_description_content = ParameterValue(
        Command(['xacro ', model_path, ' publish_odom_tf:=false']),
        value_type=str
    )

    gazebo_node = ExecuteProcess(
        cmd=[
            'gzserver',
            #'gazebo',
            '--verbose',
            world_path,
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so'
        ],
        output='screen'
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen'
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'basic_diff_drive_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.10'
        ],
        output='screen'
    )

    delayed_spawn_entity_node = TimerAction(
        period=3.0,
        actions=[spawn_entity_node]
    )

    # 唯一新增的节点。name 必须与 ekf.yaml 顶层 key 'ekf_filter_node' 逐字一致，
    # 否则参数静默不加载、节点以全默认值运行且不报任何错。
    # use_sim_time 写在 ekf.yaml 里，不在这里重复设置。
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path],
        output='screen'
    )

    # [2026-11-29 T2 组] IMU 旁路修正节点，插在 /imu 与 EKF 之间。
    # 为什么用独立节点而不是改插件：插件是第三方二进制，改它要重编 gazebo_ros；
    # 重发一份消息即可补全协方差、扣零偏，与 /odom 的 relay 处置同一手法。
    #
    # 为什么 on_exit 挂 Shutdown：本节点在零偏标定不可信时会 fatal 并非零退出
    # （fail fast）。若 launch 照常跑下去，EKF 会退回到只用 /odom 的状态，
    # 而实验标签仍写着「已接 IMU」——正是要防的静默退化。故节点一退出就整场结束。
    # 代价：Gazebo 已跑时一次标定失败会让整轮报废，需要人工排查后重启；这是刻意的。
    imu_fix_node = Node(
        package='patrol_odom_tf',
        executable='imu_covariance_fix',
        name='imu_covariance_fix',
        parameters=[{'use_sim_time': True}],
        output='screen',
        on_exit=Shutdown()
    )

    return LaunchDescription([
        gazebo_node,
        robot_state_publisher_node,
        delayed_spawn_entity_node,
        # relay 排在 ekf_node 之前只是「尽量早」，不构成保证：launch 按顺序触发
        # 但各进程并行初始化，relay 的发布者未必在 EKF 首个周期前就就绪。
        # 真正兜底的是 ekf.yaml 的 sensor_timeout=0.1 s —— 该传感器暂时没数据时
        # EKF 只跳过它、不退出，等 relay 起来后自动接上，故无需额外定时器或延迟。
        imu_fix_node,
        ekf_node
    ])