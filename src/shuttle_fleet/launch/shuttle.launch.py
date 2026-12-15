import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    core_prefix = get_package_prefix('shuttle_core')
    fleet_share = get_package_share_directory('shuttle_fleet')

    work_dir = os.path.abspath(context.launch_configurations['work_dir'])
    enable_core = _as_bool(context.launch_configurations['enable_core'])
    enable_web = _as_bool(context.launch_configurations['enable_web'])
    udp_port = int(context.launch_configurations['udp_port'])
    http_api_port = int(context.launch_configurations['http_api_port'])
    web_port = int(context.launch_configurations['web_port'])
    topic_prefix = context.launch_configurations['topic_prefix']
    publish_rate_hz = float(context.launch_configurations['publish_rate_hz'])
    peer_timeout_sec = float(context.launch_configurations['peer_timeout_sec'])
    default_layer = int(context.launch_configurations['default_layer'])
    qos_reliable = _as_bool(context.launch_configurations['qos_reliable'])

    os.makedirs(os.path.join(work_dir, 'logs'), exist_ok=True)

    linux_shuttle_bin = os.path.join(core_prefix, 'lib', 'shuttle_core', 'linux_shuttle')
    param_lib_path = os.path.join(core_prefix, 'lib', 'libparam_set.so')
    web_script = os.path.join(fleet_share, 'web', 'py-app.py')

    actions = []

    # 1. C 实时主控（纯 C 独立进程，故障与 ROS 2 完全隔离）
    if enable_core:
        core_env = os.environ.copy()
        core_env['SHUTTLE_FLEET_UDP_HOST'] = '127.0.0.1'
        core_env['SHUTTLE_FLEET_UDP_PORT'] = str(udp_port)
        actions.append(
            ExecuteProcess(
                cmd=[linux_shuttle_bin],
                cwd=work_dir,
                env=core_env,
                output='screen',
            )
        )

    # 2. C++ ROS 2 同层多车协同节点（原生类型传参，严格兼容 ROS 2 Foxy）
    actions.append(
        Node(
            package='shuttle_fleet',
            executable='fleet_node',
            name='shuttle_fleet_node',
            output='screen',
            parameters=[{
                'udp_bind_host': '127.0.0.1',
                'udp_port': udp_port,
                'http_api_host': '127.0.0.1',
                'http_api_port': http_api_port,
                'topic_prefix': topic_prefix,
                'publish_rate_hz': publish_rate_hz,
                'peer_timeout_sec': peer_timeout_sec,
                'default_layer': default_layer,
                'qos_reliable': qos_reliable,
            }],
        )
    )

    # 3. Web 监控与热力图网关（通过环境变量定位运行目录、libparam_set.so 与 fleet_node API）
    if enable_web:
        web_env = os.environ.copy()
        web_env['SHUTTLE_WORK_DIR'] = work_dir
        web_env['SHUTTLE_HTTP_PORT'] = str(web_port)
        web_env['SHUTTLE_FLEET_API_URL'] = f'http://127.0.0.1:{http_api_port}/fleet_state'
        if os.path.exists(param_lib_path):
            web_env['SHUTTLE_PARAM_LIB'] = param_lib_path

        actions.append(
            ExecuteProcess(
                cmd=['python3', web_script],
                cwd=os.path.join(fleet_share, 'web'),
                env=web_env,
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    default_work_dir = os.environ.get('SHUTTLE_WORK_DIR', os.getcwd())

    return LaunchDescription([
        DeclareLaunchArgument(
            'work_dir',
            default_value=default_work_dir,
            description='现场运行目录（包含 config/config.json、logs/、position_data.csv）',
        ),
        DeclareLaunchArgument(
            'enable_core',
            default_value='true',
            description='是否拉起 C 实时主控 linux_shuttle（无硬件联调可设为 false）',
        ),
        DeclareLaunchArgument(
            'enable_web',
            default_value='true',
            description='是否拉起 Web 监控服务 py-app.py',
        ),
        DeclareLaunchArgument(
            'udp_port',
            default_value='5002',
            description='linux_shuttle 向 fleet_node 上报状态的本机 UDP 端口',
        ),
        DeclareLaunchArgument(
            'http_api_port',
            default_value='5001',
            description='fleet_node 暴露多车状态 JSON 的本机 HTTP 端口',
        ),
        DeclareLaunchArgument(
            'web_port',
            default_value='8000',
            description='浏览器访问 Web 监控与热力图的 HTTP 端口',
        ),
        DeclareLaunchArgument(
            'topic_prefix',
            default_value='/shuttle',
            description='同层状态话题前缀（实际话题为 <prefix>/layer_<z>/state）',
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='5.0',
            description='本车状态向同层广播的频率 (Hz)',
        ),
        DeclareLaunchArgument(
            'peer_timeout_sec',
            default_value='3.0',
            description='同层他车超时离线剔除阈值 (秒)',
        ),
        DeclareLaunchArgument(
            'default_layer',
            default_value='0',
            description='开机未定位前的默认监听楼层（0=等待本车上报 cur_z；调试可设为 1）',
        ),
        DeclareLaunchArgument(
            'qos_reliable',
            default_value='false',
            description='ROS 2 QoS 开关：false=BestEffort(推荐工业Wi-Fi)，true=Reliable',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
