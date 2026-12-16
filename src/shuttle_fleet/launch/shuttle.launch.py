# ==============================================================================
# Linux Shuttle ROS 2 统一启动编排文件 (兼容 ROS 2 Foxy)
#
# 本文件一次拉起以下 3 个相互解耦的进程：
#   1. linux_shuttle (shuttle_core) : C/C++ 实时底盘主控与本地表单执行，通过 UDP 5002 上报状态
#   2. fleet_node    (shuttle_fleet): C++ ROS 2 同层多车同步节点，通过话题与他车互发并在 HTTP 5001 汇总
#   3. py-app.py     (shuttle_fleet): Python Web 服务 (8000 端口)，负责单车网页控制与多车热力图展示
#
# 外部覆写参数示例：
#   ./scripts/start_ros2.sh enable_core:=false default_layer:=1 publish_rate_hz:=10.0
# ==============================================================================
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node


# 将 launch 字符串参数统一转为布尔值（支持 1/true/yes/on）
def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


# 根据启动参数动态装配需要拉起的进程与 ROS 2 节点列表
def _launch_setup(context, *args, **kwargs):
    # step 1: 定位安装产物目录并读取解析全部 launch 参数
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

    # 确保运行目录下的 logs/ 存在，供主控与脚本写日志
    os.makedirs(os.path.join(work_dir, 'logs'), exist_ok=True)

    # 拼出 3 个目标程序在 install/ 中的实际路径
    linux_shuttle_bin = os.path.join(core_prefix, 'lib', 'shuttle_core', 'linux_shuttle')
    param_lib_path = os.path.join(core_prefix, 'lib', 'libparam_set.so')
    web_script = os.path.join(fleet_share, 'web', 'py-app.py')

    actions = []

    # step 2: 进程 1 —— C 实时底盘主控 linux_shuttle（shuttle_core 包）
    # 职责：控制 CAN 电机、IO 光电、扫码器、双相机避障以及本地 CSV 表单入/出库任务，
    #       并通过 TCP 5000 供网页控制、通过本机 UDP (默认 5002) 向 fleet_node 汇报位置和轨迹。
    # 特点：独立纯 C/C++ 进程，不直接依赖 ROS 2，即使 ROS 2 异常也不影响底盘安全运行。
    if enable_core:
        core_env = os.environ.copy()
        core_env['SHUTTLE_FLEET_UDP_HOST'] = '127.0.0.1'    # 本机状态上报目标 IP
        core_env['SHUTTLE_FLEET_UDP_PORT'] = str(udp_port)  # 本机状态上报目标 UDP 端口（默认 5002）
        actions.append(
            ExecuteProcess(
                cmd=[linux_shuttle_bin],
                cwd=work_dir,                      # 在运行目录启动，读取该目录下的 config/ 与 *.csv
                env=core_env,                      # type: ignore[arg-type]
                output='screen',
            )
        )

    # step 3: 节点 2 —— C++ ROS 2 同层多车协同节点 fleet_node（shuttle_fleet 包）
    # 职责：
    #   - 接收本车 linux_shuttle 发来的本机 UDP 状态包；
    #   - 按本车所在楼层 Z 动态发布/订阅 /shuttle/layer_<z>/state，与同层他车互通位置、轨迹和状态；
    #   - 自动剔除超时离线的他车，并在本机 HTTP 5001 (/fleet_state) 汇总输出 JSON 给网页前端。
    actions.append(
        Node(
            package='shuttle_fleet',
            executable='fleet_node',
            name='shuttle_fleet_node',
            output='screen',
            parameters=[{
                'udp_bind_host': '127.0.0.1',        # 监听本机底盘上报的网卡地址
                'udp_port': udp_port,                # 监听底盘状态包的 UDP 端口（默认 5002）
                'http_api_host': '127.0.0.1',        # 暴露聚合状态 JSON 的本机地址
                'http_api_port': http_api_port,      # 暴露聚合状态 JSON 的 HTTP 端口（默认 5001）
                'topic_prefix': topic_prefix,        # 同层话题前缀（默认 /shuttle -> /shuttle/layer_1/state）
                'publish_rate_hz': publish_rate_hz,  # 向 ROS 2 广播本车状态的频率（默认 5.0 Hz）
                'peer_timeout_sec': peer_timeout_sec,# 超过该秒数未收到某台他车消息即判定离线并移除（默认 3.0s）
                'default_layer': default_layer,      # 尚未收到本车坐标前的默认监听楼层（0=等待定位；无硬件联调可设 1）
                'qos_reliable': qos_reliable,        # 通信可靠性：False=BestEffort(推荐工业Wi-Fi)，True=Reliable
            }],
        )
    )

    # step 4: 进程 3 —— Python Web 监控与热力图网关 py-app.py（shuttle_fleet 包）
    # 职责：
    #   - 提供浏览器 8000 端口操作界面（手动控制、参数配置、日志下载、多车热力图）；
    #   - 通过 TCP 5000 与 linux_shuttle 交互，通过 HTTP 5001 代理 /fleet_state 拉取同层多车数据。
    if enable_web:
        web_env = os.environ.copy()
        web_env['SHUTTLE_WORK_DIR'] = work_dir                                        # 指定 config.json 与 CSV 所在运行目录
        web_env['SHUTTLE_HTTP_PORT'] = str(web_port)                                  # 网页访问端口（默认 8000）
        web_env['SHUTTLE_FLEET_API_URL'] = f'http://127.0.0.1:{http_api_port}/fleet_state'  # fleet_node 聚合接口地址
        if os.path.exists(param_lib_path):
            web_env['SHUTTLE_PARAM_LIB'] = param_lib_path                             # 指向编译产出的 libparam_set.so 供读写参数

        actions.append(
            ExecuteProcess(
                cmd=['python3', web_script],
                cwd=os.path.join(fleet_share, 'web'),
                env=web_env,                       # type: ignore[arg-type]
                output='screen',
            )
        )

    return actions


# 声明全部可从命令行覆盖的 launch 参数，并交由 _launch_setup 装配节点
def generate_launch_description():
    # 默认工作目录优先取环境变量 SHUTTLE_WORK_DIR，未设置则取当前执行目录
    default_work_dir = os.environ.get('SHUTTLE_WORK_DIR', os.getcwd())

    return LaunchDescription([
        # 运行根目录：存放现场配置 config/、点位与任务表 *.csv 以及运行日志 logs/
        DeclareLaunchArgument(
            'work_dir',
            default_value=default_work_dir,
            description='现场运行目录（包含 config/config.json、logs/、position_data.csv）',
        ),
        # 是否启动底盘主控 linux_shuttle（纯软件/单机多车仿真联调时设为 false，同时跳过避障相机）
        DeclareLaunchArgument(
            'enable_core',
            default_value='true',
            description='是否拉起 C 实时主控 linux_shuttle（无硬件联调可设为 false）',
        ),
        # 是否启动网页监控后端 py-app.py（不需要网页时可设为 false）
        DeclareLaunchArgument(
            'enable_web',
            default_value='true',
            description='是否拉起 Web 监控服务 py-app.py',
        ),
        # 底盘进程与 fleet_node 之间的本机状态上报 UDP 端口（须与两边一致）
        DeclareLaunchArgument(
            'udp_port',
            default_value='5002',
            description='linux_shuttle 向 fleet_node 上报状态的本机 UDP 端口',
        ),
        # fleet_node 给 py-app.py 提供同层车辆 JSON 的本机 HTTP 端口
        DeclareLaunchArgument(
            'http_api_port',
            default_value='5001',
            description='fleet_node 暴露多车状态 JSON 的本机 HTTP 端口',
        ),
        # 浏览器访问控制台与热力图的 HTTP 端口（http://<小车IP>:8000）
        DeclareLaunchArgument(
            'web_port',
            default_value='8000',
            description='浏览器访问 Web 监控与热力图的 HTTP 端口',
        ),
        # ROS 2 同层互订话题前缀，最终按楼层拼接为 <prefix>/layer_<z>/state
        DeclareLaunchArgument(
            'topic_prefix',
            default_value='/shuttle',
            description='同层状态话题前缀（实际话题为 <prefix>/layer_<z>/state）',
        ),
        # 本车向同层他车广播当前位置/轨迹/状态的频率（范围 1~20 Hz）
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='5.0',
            description='本车状态向同层广播的频率 (Hz)',
        ),
        # 同层他车失联超过该秒数后从缓存和热力图移除，避免残留离线“幽灵车”
        DeclareLaunchArgument(
            'peer_timeout_sec',
            default_value='3.0',
            description='同层他车超时离线剔除阈值 (秒)',
        ),
        # 未收到本车地码前的默认楼层（实车保持 0 等真实定位；无硬件联调可设 1 直接看第 1 层）
        DeclareLaunchArgument(
            'default_layer',
            default_value='0',
            description='开机未定位前的默认监听楼层（0=等待本车上报 cur_z；调试可设为 1）',
        ),
        # ROS 2 传输可靠性：工业 Wi-Fi 推荐 false (BestEffort 降低抖动卡顿)，有线或强可靠需求可设 true
        DeclareLaunchArgument(
            'qos_reliable',
            default_value='false',
            description='ROS 2 QoS 开关：false=BestEffort(推荐工业Wi-Fi)，true=Reliable',
        ),
        # 使用 OpaqueFunction 在解析完以上参数后再构建具体节点动作
        OpaqueFunction(function=_launch_setup),
    ])
