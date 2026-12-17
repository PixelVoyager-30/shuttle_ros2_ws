#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import struct
import socket
import threading
import os
import json
import csv
import re
import urllib.parse
import urllib.request
import urllib.error
import mimetypes
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import math
import ctypes
import logging
from logging.handlers import RotatingFileHandler

# ==================路径配置（兼容 ROS 2 install/ 与传统目录）====================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WEB_FS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, 'fs'))
WORK_DIR = os.path.abspath(
    os.environ.get('SHUTTLE_WORK_DIR') or os.path.join(SCRIPT_DIR, '..')
)

# ==================日志配置（自动轮转，防止日志无限增长）====================
LOG_DIR = os.path.join(WORK_DIR, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
LOG_DIR_ABS = os.path.abspath(LOG_DIR)

# linux_shuttle.log 及轮转文件：.1 / .10 / .2026-10-28
SHUTTLE_LOG_RE = re.compile(r'^linux_shuttle\.log(?:\.\d+|\.\d{4}-\d{2}-\d{2})?$')

logger = logging.getLogger('shuttle_web')
logger.setLevel(logging.INFO)

_handler = RotatingFileHandler(
    os.path.join(LOG_DIR, 'web_service.log'),
    maxBytes=5 * 1024 * 1024,   # 5MB 自动轮转
    backupCount=3,               # 保留 3 个历史文件
    encoding='utf-8'
)
_handler.setFormatter(logging.Formatter('%(asctime)s [%(levelname)s] %(message)s'))
logger.addHandler(_handler)

# ==================网页参数配置文件====================
CONFIG_FILE = os.path.join(WORK_DIR, 'config', 'config.json')

# ========== Parameter_Set C 库加载 ==========
try:
    # 尝试多个可能的库路径（优先环境变量与工作目录，再兜底 LD_LIBRARY_PATH / ROS 2 install/lib）
    lib_candidates = []
    env_param_lib = os.environ.get('SHUTTLE_PARAM_LIB', '').strip()
    if env_param_lib:
        lib_candidates.append(env_param_lib)
    lib_candidates.extend([
        os.path.join(WORK_DIR, '..', 'ros2_ws', 'install', 'shuttle_core', 'lib', 'libparam_set.so'),
        os.path.join(WORK_DIR, 'build', 'lib', 'libparam_set.so'),
        os.path.join(SCRIPT_DIR, '..', 'build', 'lib', 'libparam_set.so'),
        'libparam_set.so',
    ])

    param_set_lib = None
    for lib_path in lib_candidates:
        try:
            if lib_path == 'libparam_set.so' or os.path.exists(lib_path):
                param_set_lib = ctypes.CDLL(lib_path)
                logger.info(f"成功加载 Parameter_Set 库: {lib_path}")
                break
        except OSError as err:
            logger.warning(f"尝试加载 Parameter_Set 库失败 ({lib_path}): {err}")
            continue

    if param_set_lib:
        # 定义函数原型
        # int test_param_interface(void)
        param_set_lib.test_param_interface.argtypes = []
        param_set_lib.test_param_interface.restype = None

        # int Read_Data_From_Json(const char *file, const char *param_name)
        param_set_lib.Read_Data_From_Json.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
        param_set_lib.Read_Data_From_Json.restype = ctypes.c_int

        # int Write_Data_To_Json(const char *file, const char *param_name, double value)
        param_set_lib.Write_Data_To_Json.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_double]
        param_set_lib.Write_Data_To_Json.restype = ctypes.c_int
    else:
        logger.warning("未找到 libparam_set.so，参数设置功能将不可用")
except Exception as e:
    logger.error(f"加载 Parameter_Set 库失败: {e}")
    param_set_lib = None



# ========== 配置 ==========
MAIN_TCP_HOST = os.environ.get('SHUTTLE_MAIN_TCP_HOST', '127.0.0.1')
MAIN_TCP_PORT = int(os.environ.get('SHUTTLE_MAIN_TCP_PORT', '5000'))
HTTP_PORT = int(os.environ.get('SHUTTLE_HTTP_PORT', '8000'))
FLEET_API_URL = os.environ.get('SHUTTLE_FLEET_API_URL', 'http://127.0.0.1:5001/fleet_state')
POSITION_DATA_CSV = os.path.abspath(os.path.join(WORK_DIR, 'position_data.csv'))

# ========== 全局状态 ==========
main_tcp_socket = None
main_tcp_connected = False
main_tcp_lock = threading.Lock()

# WebCtl 控制字典
WebCtl = {
    "stop": 1, "mode": 0, "activate": 0, "reset": 0,
    "Sforward": 0, "Cleft": 0, "Cright": 0, "Sback": 0,
    "cross": 0, "straight": 0, "up": 0, "location": 0,
    "leftup": 0, "leftdown": 0, "rightup": 0, "rightdown": 0,
    "lever_init": 0, "tleft": 0, "tright": 0, "telescope_init": 0,
    "server": 0, "client": 0, "udp": 0,
    "web_mode": 0, "web_stop": 0,"web_para_change":0,
    "traverse_start": 0   # 遍历开关，0为关闭，1为开始遍历。遍历开关会随 WebCtl 数据包一起发送给 C 端。
}

show_data = [0] * 254


# 线程锁
webctl_lock = threading.Lock()
show_data_lock = threading.Lock()
config_lock = threading.Lock()

# ========== 工具函数 ==========

# 将 CSV 中的可选数字字段转换为 int/float，空值或非法值返回 None。
def parse_optional_number(value):
    if value is None:
        return None
    value = str(value).strip()
    if value == "":
        return None
    try:
        numeric = float(value)
        if numeric.is_integer():
            return int(numeric)
        return numeric
    except ValueError:
        return None


# ========== 日志文件下载 ==========

def format_log_size(size):
    """把字节数格式化为便于阅读的文件大小。"""
    size = int(size or 0)
    if size >= 1024 * 1024 * 1024:
        return f"{size / (1024 * 1024 * 1024):.2f} GB"
    if size >= 1024 * 1024:
        return f"{size / (1024 * 1024):.2f} MB"
    if size >= 1024:
        return f"{size / 1024:.2f} KB"
    return f"{size} B"


def resolve_shuttle_log(filename):
    """校验文件名并返回 logs 目录下的路径（不保证文件存在），非法返回 None。"""
    if not filename or os.path.basename(filename) != filename:
        return None
    if not SHUTTLE_LOG_RE.match(filename):
        return None

    path = os.path.join(LOG_DIR_ABS, filename)

    # 再次确认解析后的真实路径仍在 logs 目录内，防止路径穿越
    if os.path.dirname(os.path.realpath(path)) != os.path.realpath(LOG_DIR_ABS):
        return None
    return path


def list_shuttle_logs():
    """列出 logs 目录下所有 linux_shuttle.log 及其轮转文件，按修改时间倒序。"""
    files = []
    if not os.path.isdir(LOG_DIR_ABS):
        return files

    try:
        names = os.listdir(LOG_DIR_ABS)
    except OSError as e:
        logger.error(f"读取日志目录失败 {LOG_DIR_ABS}: {e}")
        return files

    for name in names:
        if not SHUTTLE_LOG_RE.match(name):
            continue

        path = os.path.join(LOG_DIR_ABS, name)
        if os.path.islink(path) or not os.path.isfile(path):
            continue

        try:
            st = os.stat(path)
        except OSError:
            continue

        files.append({
            "name": name,
            "size": st.st_size,
            "size_text": format_log_size(st.st_size),
            "mtime": int(st.st_mtime),
            "mtime_text": time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(st.st_mtime)),
        })

    files.sort(key=lambda item: item["mtime"], reverse=True)
    return files

def load_heatmap_options():
    """仅读取展示配置，不将数据库或 SNMP 连接信息返回浏览器。"""
    values = {}
    config_path = os.path.join(os.path.dirname(POSITION_DATA_CSV), 'config', 'rssi.conf')
    try:
        with open(config_path, encoding='utf-8') as config_file:
            for line in config_file:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                key, separator, value = line.partition('=')
                if not separator:
                    raise ValueError('信号配置格式错误')
                values[key.strip()] = value.strip()
    except FileNotFoundError:
        pass  # 未部署独立配置时，仍允许浏览已有的本地记录。
    enabled = int(values.get('enabled', '0'))
    minimum = int(values.get('signal_min', '-90'))
    maximum = int(values.get('signal_max', '-50'))
    if enabled not in (0, 1) or minimum >= maximum:
        raise ValueError('信号配置的开关或色标范围无效')
    return {
        "enabled": bool(enabled),
        "unit": values.get('signal_unit', ''),
        "minimum": minimum,
        "maximum": maximum,
    }


# 从同一次打开的文件句柄读取内容和修改时间版本；不连接数据库或设备。
def load_position_heatmap(layer=None):
    points = []
    try:
        options = load_heatmap_options()
        with open(POSITION_DATA_CSV, 'r', encoding='utf-8-sig', newline='') as csv_file:
            snapshot = os.fstat(csv_file.fileno())
            reader = csv.DictReader(csv_file)
            valid_headers = (
                ['xyz', 'distance_x', 'distance_y', 'state', 'junction', 'RSSI'],
                ['xyz', 'distance_x', 'distance_y', 'state', 'junction', 'RSSI', 'pallet_id'],
                ['xyz', 'distance_x', 'distance_y', 'state', 'junction', 'RSSI', 'pallet_id', 'location'],
            )
            if reader.fieldnames not in valid_headers:
                raise ValueError('点位文件表头不符合六列、七列或八列格式')
            has_pallet_col = (len(reader.fieldnames) >= 7)
            has_location_col = (len(reader.fieldnames) >= 8)
            for row in reader:
                x, y, z = (int(part) for part in row['xyz'].split('/'))
                rssi_text = row['RSSI'].strip()
                rssi = int(rssi_text) if rssi_text else None
                item = {
                    "code": f"{x}/{y}/{z}", "x": x, "y": y, "z": z,
                    "distance_x": int(row['distance_x']),
                    "distance_y": int(row['distance_y']),
                    "state": int(row['state']),
                    "junction": int(row['junction']),
                    "rssi": None if rssi == -999 else rssi,
                }
                if has_pallet_col:
                    item["pallet_id"] = (row.get('pallet_id') or '').strip()
                if has_location_col:
                    item["location"] = int(row['location'])
                points.append(item)
    except FileNotFoundError:
        return {"status": "error", "msg": "尚无点位数据，请完成现场配置并启动采集"}
    except (OSError, ValueError, TypeError, AttributeError) as error:
        return {"status": "error", "msg": f"读取热力地图失败: {error}"}

    layers = sorted({point["z"] for point in points})
    if layer not in layers:
        layer = layers[0] if layers else None
    total_points = len(points)
    points = sorted((point for point in points if point["z"] == layer),
                    key=lambda point: (point["x"], point["y"]))
    rows = [point["x"] for point in points]
    columns = [point["y"] for point in points]
    return {
        "status": "success", "layers": layers, "layer": layer, "points": points,
        "total_points": total_points,
        "measured_count": sum(point["rssi"] is not None for point in points),
        "row_min": min(rows) if rows else None,
        "row_max": max(rows) if rows else None,
        "col_min": min(columns) if columns else None,
        "col_max": max(columns) if columns else None,
        "updated_at": snapshot.st_mtime,
        "version": f"{snapshot.st_dev}:{snapshot.st_ino}:{snapshot.st_mtime_ns}:{snapshot.st_size}",
        "signal": options,
    }

def recv_exact(sock, n_bytes, timeout=1.0):
    """
    从 socket 精确接收 n_bytes 字节，处理 TCP 拆包问题
    """
    data = b''
    sock.settimeout(timeout)
    while len(data) < n_bytes:
        try:
            chunk = sock.recv(n_bytes - len(data))
            if not chunk:
                return None
            data += chunk
        except socket.timeout:
            return None
        except Exception:
            return None
    return data

def connect_to_main():
    """连接到 main.c 的 Web 控制服务端"""
    global main_tcp_socket, main_tcp_connected
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5)
        sock.connect((MAIN_TCP_HOST, MAIN_TCP_PORT))
        sock.settimeout(None)
        with main_tcp_lock:
            if main_tcp_socket:
                try: main_tcp_socket.close()
                except: pass
            main_tcp_socket = sock
            main_tcp_connected = True
        logger.info(f"TCP 已连接到 main.c 服务端：{MAIN_TCP_HOST}:{MAIN_TCP_PORT}")
        return True
    except Exception as e:
        logger.warning(f"TCP 连接 main.c 服务端失败：{e}")
        with main_tcp_lock:
            main_tcp_connected = False
            main_tcp_socket = None
        return False

def reset_webctl_all():
    """
    清零 WebCtl 中的所有字段
    必须在 webctl_lock 保护下调用
    """
    global WebCtl
    for key in WebCtl:
        WebCtl[key] = 0
    # 同步辅助变量
    WebCtl["web_mode"] = 0
    WebCtl["web_stop"] = 0

def pack_webctl_binary():
    """将 WebCtl 字典打包为与 C 端一致的 35 字节负载。"""
    with webctl_lock:
        webctl_data = [
            WebCtl["stop"], WebCtl["mode"], WebCtl["activate"], WebCtl["reset"],
            WebCtl["Sforward"], WebCtl["Sback"], WebCtl["Cleft"], WebCtl["Cright"],
            WebCtl["straight"], WebCtl["cross"], WebCtl["up"], WebCtl["location"],
            WebCtl["leftup"], WebCtl["leftdown"], WebCtl["rightup"], WebCtl["rightdown"],
            WebCtl["lever_init"], WebCtl["tleft"], WebCtl["tright"], WebCtl["telescope_init"],
            WebCtl["server"], WebCtl["client"], WebCtl["udp"],
            WebCtl["web_mode"], WebCtl["web_stop"],
            WebCtl["web_para_change"],
            # 使用第一个预留位发送遍历开关状态，其余 8 字节预留清零。
            WebCtl["traverse_start"],
            0, 0, 0, 0, 0, 0, 0, 0
        ]
    return struct.pack('35B', *webctl_data)

def send_webctl_to_main():
    """将解析后的 WebCtl 数据发送给 main.c（修复数据包格式）"""
    global main_tcp_socket, main_tcp_connected

    binary_data = pack_webctl_binary()
    header = struct.pack('<H', 0xAA55)  # 小端序（C端通常用小端）
    length = struct.pack('<H', len(binary_data))  # 小端序
    packet = header + length + binary_data

    logger.debug(f"TCP 发送数据：{packet.hex()}")

    with main_tcp_lock:
        if not main_tcp_connected:
            if not connect_to_main():
                return False
        
        try:
            if main_tcp_socket:
                main_tcp_socket.sendall(packet)
                return True
        except Exception as e:
            logger.error(f"TCP 发送数据失败：{e}")
            main_tcp_connected = False
            main_tcp_socket = None
            
    return False

def receive_status_from_main():
    """从 main.c 接收状态数据（后台线程）更新 show_data（修复接收逻辑）"""
    global main_tcp_socket, main_tcp_connected, show_data, FlashInfo
    MAGIC_NUMBER = 0xAA55
    SHOW_DATA_SIZE = 254

    while True:
        sock = None
        with main_tcp_lock:
            if main_tcp_connected and main_tcp_socket:
                sock = main_tcp_socket
        
        if sock:
            try:
                # 修复：按小端序解析header
                header = recv_exact(sock, 4, timeout=0.5)
                if header is None:
                    time.sleep(0.1)
                    continue

                # 小端序解析magic和length（关键修复）
                magic = struct.unpack('<H', header[:2])[0]
                length = struct.unpack('<H', header[2:4])[0]
                
                if magic != MAGIC_NUMBER:
                    logger.warning(f"TCP 魔术数错误：{hex(magic)}，期望{hex(MAGIC_NUMBER)}")
                    continue

                if length != SHOW_DATA_SIZE:
                    logger.warning(f"TCP 数据长度错误：{length}，期望{SHOW_DATA_SIZE}")
                    continue

                data = recv_exact(sock, SHOW_DATA_SIZE, timeout=1.0)
                if data is None or len(data) != SHOW_DATA_SIZE:
                    logger.warning(f"TCP 接收数据长度不足：{len(data) if data else 0}")
                    continue

                
                with show_data_lock:
                    show_data = list(data)    # 完整保存了 C 端上报的 254 字节。网页随后通过 /upload.cgi 获取完整 show_data，并在 JavaScript 中解析
                    if show_data[29] == 1:
                        WebCtl["activate"] = 0

            except Exception as e:
                logger.error(f"TCP 接收线程异常：{e}")
                with main_tcp_lock:
                    main_tcp_connected = False
                    main_tcp_socket = None
                time.sleep(1)
        else:
            if not main_tcp_connected:
                connect_to_main()

            time.sleep(1)

def keep_main_connection():
    """保持与 main.c 的连接（心跳）"""
    global main_tcp_socket, main_tcp_connected
    while True:
        time.sleep(10)
        if main_tcp_connected and main_tcp_socket:
            try:
                with main_tcp_lock:
                    if main_tcp_socket:
                        # 心跳包：magic + 长度0
                        header = struct.pack('<H', 0xAA55)
                        length = struct.pack('<H', 0)
                        main_tcp_socket.sendall(header + length)
            except Exception:
                with main_tcp_lock:
                    main_tcp_connected = False
                    main_tcp_socket = None




# ========== ROS 2 同层车队状态代理 ==========
def fetch_fleet_state():
    """从本机 C++ fleet_node HTTP 接口拉取同层多车实时状态。"""
    try:
        req = urllib.request.Request(FLEET_API_URL, headers={'Accept': 'application/json'})
        with urllib.request.urlopen(req, timeout=0.5) as resp:
            raw = resp.read().decode('utf-8')
            data = json.loads(raw)
            if isinstance(data, dict):
                return data
    except (urllib.error.URLError, socket.timeout, TimeoutError, OSError, ValueError) as exc:
        logger.debug(f"拉取 ROS 2 多车状态失败 ({FLEET_API_URL}): {exc}")
    return {
        "status": "offline",
        "active_layer": 0,
        "topic": "",
        "self_online": False,
        "self_board_id": 0,
        "peer_count": 0,
        "updated_at_ms": int(time.time() * 1000),
        "self": None,
        "peers": [],
        "vehicles": [],
        "msg": "ROS 2 多车节点未连接（等待 shuttle_fleet_node 启动）",
    }


# ========== HTTP 请求处理器 ==========
class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

class RequestHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, format, *args):
        pass

    # 统一发送 JSON 响应，供热力地图等接口返回结构化数据
    def send_json_response(self, response, code=200):
        body = json.dumps(response, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        query = urllib.parse.parse_qs(parsed.query)

        # 关键修复：前端请求的是 /WebCtl.cgi（不是/webctl）
        if path == '/WebCtl.cgi':
#            print('WebCtl.cgi----------------------------\n')
            self.handle_webctl(query, is_post=False)
        elif path == '/upload.cgi':
#            print('upload.cgi----------------------------\n')
            self.handle_upload_cgi()
        elif path == '/heatmap_data':                 # Note:newly added code
            self.handle_heatmap_data(query)
        elif path == '/fleet_state':
            self.handle_fleet_state()
        elif path == '/set_err.cgi':
            logger.info('set_err.cgi 请求')
            self.handle_set_err_cgi(query)
        elif path == '/logs.cgi':
            self.handle_logs_cgi(query)
        elif path == '/config':   # 新增：返回当前配置（合并后）
            logger.info('config 请求')
            cfg = "config"
            body = json.dumps(cfg).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.serve_static_file(path)

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        # 关键修复：POST请求路径匹配
        if path == '/WebCtl.cgi':
            logger.info('POST WebCtl.cgi 请求')
            content_length = int(self.headers.get('Content-Length', 0))
            post_data = self.rfile.read(content_length).decode('utf-8')
            params = urllib.parse.parse_qs(post_data)
            self.handle_webctl(params, is_post=True)
        elif path == '/config':   # 新增：保存配置（JSON body）
            logger.info('POST config 请求')
            content_length = int(self.headers.get('Content-Length', 0))
            raw = self.rfile.read(content_length).decode('utf-8')
            try:
                logger.info('config 保存请求')
                # new_cfg = json.loads(raw)
                # # 合并到默认并持久化
                # merged = DEFAULT_PARAMS.copy()
                # if isinstance(new_cfg, dict):
                #     merged.update(new_cfg)
                # # 保存磁盘
                # ok = save_config(merged)
                # if ok:
                #     # 立即应用配置到运行时
                #     # apply_config_to_runtime()
                #     resp = {"status": "success", "config": merged}
                #     code = 200
                # else:
                #     resp = {"status": "error", "msg": "保存配置失败"}
                #     code = 500
            except Exception as e:
                resp = {"status": "error", "msg": f"解析 JSON 失败: {e}"}
                code = 400

            body = json.dumps(resp).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404, "Not Found")

    def serve_static_file(self, path):
        if '..' in path or path.startswith('/..'):
            self.send_error(403, "Forbidden")
            return

        if path == '/':
            path = '/index.html'

        local_path = os.path.join(WEB_FS_DIR, path.lstrip('/'))
        abs_fs = WEB_FS_DIR
        abs_path = os.path.abspath(local_path)
        if not abs_path.startswith(abs_fs):
            self.send_error(403, "Forbidden")
            return

        if not os.path.exists(local_path) or os.path.isdir(local_path):
            self.send_error(404, "File not found")
            return

        try:
            with open(local_path, 'rb') as f:
                content = f.read()
            mime_type, _ = mimetypes.guess_type(local_path)
            if mime_type is None:
                mime_type = 'application/octet-stream'
            self.send_response(200)
            self.send_header('Content-Type', mime_type)
            self.send_header('Content-Length', str(len(content)))
            self.end_headers()
            self.wfile.write(content)
        except Exception as e:
            self.send_error(500, f"Internal server error: {e}")

    # 处理前端热力地图数据请求，并返回 position_data.csv 的 JSON 点位数据
    def handle_heatmap_data(self, query):
        layer_raw = query.get('layer', [None])[0]
        try:
            layer = int(layer_raw) if layer_raw is not None else None
            if layer is not None and not 0 <= layer <= 255:
                raise ValueError('层号超出车辆协议范围')
        except (TypeError, ValueError):
            self.send_json_response({"status": "error", "msg": "层号必须是 0..255 的整数"}, 400)
            return
        try:
            self.send_json_response(load_position_heatmap(layer))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            # 切层或离开页面会主动取消请求，已断开的浏览器不再接收响应。
            logger.debug('热力地图请求已被浏览器取消')

    # 代理 ROS 2 同层多车实时状态，供前端热力图叠加显示多车与双色轨迹
    def handle_fleet_state(self):
        try:
            self.send_json_response(fetch_fleet_state())
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            logger.debug('车队状态请求已被浏览器取消')

    # 日志文件列表/下载：/logs.cgi?action=list 或 /logs.cgi?action=download&file=xxx
    def handle_logs_cgi(self, query):
        action = (query.get('action', ['list'])[0] or 'list').lower()

        if action == 'list':
            self.send_json_response({
                "status": "success",
                "files": list_shuttle_logs(),
            })
            return

        if action == 'download':
            filename = query.get('file', [''])[0]
            path = resolve_shuttle_log(filename)
            if path is None:
                self.send_json_response({"status": "error", "msg": "非法的日志文件名"}, 400)
                return
            if os.path.islink(path) or not os.path.isfile(path):
                self.send_json_response({"status": "error", "msg": "日志文件不存在"}, 404)
                return

            try:
                file_size = os.path.getsize(path)
                log_file = open(path, 'rb')
            except OSError as e:
                logger.error(f"打开日志文件失败 {path}: {e}")
                self.send_json_response({"status": "error", "msg": "日志文件读取失败"}, 500)
                return

            sent = 0
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
                self.send_header('Content-Length', str(file_size))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()

                remaining = file_size
                while remaining > 0:
                    chunk = log_file.read(min(65536, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    sent += len(chunk)
                    remaining -= len(chunk)

                # 文件在下载过程中被轮转/截断，无法再补足 Content-Length，关闭连接
                if remaining > 0:
                    self.close_connection = True

                logger.info(
                    f"下载日志文件 {filename} 大小={file_size} 已发送={sent} "
                    f"客户端={self.client_address[0]}"
                )
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                self.close_connection = True
                logger.warning(f"客户端中断日志下载 {filename}（已发送 {sent}/{file_size} 字节）")
            except OSError as e:
                self.close_connection = True
                logger.error(f"传输日志文件失败 {filename}: {e}")
            finally:
                try:
                    log_file.close()
                except OSError:
                    pass
            return

        self.send_json_response({"status": "error", "msg": "不支持的操作"}, 400)

    def handle_webctl(self, params, is_post):
        
        # FlashInfo, 
        # 关键修复：解析参数时保留原始值（不强制转1/0，适配编号/加速度的数值）
        args = {}
        for k, v in params.items():
            if isinstance(v, list) and len(v) > 0:
                args[k] = v[0]  # 保留原始字符串值，不提前转1/0

        # 更新控制状态
        with webctl_lock:
            for pcParam, pcValue in args.items():
            	
                # 非数值参数，按1/0处理
                val = 1 if pcValue == "1" else 0
                # 先处理数值型参数（编号/加速度），避免被1/0逻辑覆盖
                # ========== 修复：穿梭车编号/加速度解析逻辑 ==========
                # 1. 穿梭车编号读取（number11）- 采用Parameter_Set.c接口
                if pcParam == "number11":
                    if pcValue == "1":
                        #直接上传从main收到的show_data[]就行
                        pass
                # 1. 穿梭车编号设置（number12）- 采用Parameter_Set.c接口
                elif pcParam == "number12":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # print('2-----------------------------\n')
                                #将新参数写入json
                                new_board_id = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"board_id", float(new_board_id))
                                        if ret == 0:
                                            logger.info(f"[board_id] 写入成功: {new_board_id}")
                                        else:
                                            logger.warning(f"[board_id] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[board_id] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取board_id
                                WebCtl["web_para_change"] = 1  # 1 = board_id
                                logger.info(f"[board_id] 已设置参数修改标志位 WebCtl[web_para_change]=1")
                            except ValueError:
                                logger.warning(f"[参数错误] number12值非法：{pcValue}")
                # 2. 直行加速度读取（number21）
                elif pcParam == "number21":
                    if pcValue == "1":
                        pass
                # 2. 直行加速度设置（number22）
                elif pcParam == "number22":
                    if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                        try:
                            #模仿穿梭车编号设置完善直行加速度设置
                            data = int(pcValue)
                            new_run_a1 = data / 10.0  # C端是*10存储，这里还原
                            # 写入JSON文件
                            if param_set_lib:
                                try:
                                    config_file = CONFIG_FILE.encode('utf-8')
                                    ret = param_set_lib.Write_Data_To_Json(config_file, b"run_a1", float(new_run_a1))
                                    if ret == 0:
                                        logger.info(f"[run_a1] 写入成功: {new_run_a1}")
                                    else:
                                        logger.warning(f"[run_a1] 写入失败: {ret}")
                                except Exception as e:
                                    logger.error(f"[run_a1] 调用C接口失败: {e}")
                            # 设置参数修改标志位，通知main.c重新读取run_a1
                            WebCtl["web_para_change"] = 2  # 2 = run_a1
                            logger.info(f"[run_a1] 已设置参数修改标志位 WebCtl[web_para_change]=2")
                        except ValueError:
                            logger.warning(f"[参数错误] number22值非法：{pcValue}")
                # 3. 横行加速度读取（number31）
                elif pcParam == "number31":
                    if pcValue == "1":
                        pass
                # 3. 横行加速度设置（number32）
                elif pcParam == "number32":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 模仿直行加速度设置补全横行加速度设置
                                data = int(pcValue)
                                new_runH_a1 = data / 10.0  # C端是*10存储，这里还原
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_a1", float(new_runH_a1))
                                        if ret == 0:
                                            logger.info(f"[runH_a1] 写入成功: {new_runH_a1}")
                                        else:
                                            logger.warning(f"[runH_a1] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_a1] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_a1
                                WebCtl["web_para_change"] = 3  # 3 = runH_a1
                                logger.info(f"[runH_a1] 已设置参数修改标志位 WebCtl[web_para_change]=3")
                            except ValueError:
                                logger.warning(f"[参数错误] number32值非法：{pcValue}")
                # 4. 切横行电机旋转圈数读取（number41）
                elif pcParam == "number41":
                    if pcValue == "1":
                        pass
                # 4. 切横行电机旋转圈数设置（number42）
                elif pcParam == "number42":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 模仿横行加速度设置修改横行电机旋转参数设置
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"flex_DD", float(data))
                                        if ret == 0:
                                            logger.info(f"[flex_DD] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[flex_DD] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[flex_DD] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取flex_DD
                                WebCtl["web_para_change"] = 4  # 4 = flex_DD
                                logger.info(f"[flex_DD] 已设置参数修改标志位 WebCtl[web_para_change]=4")
                            except ValueError:
                                logger.warning(f"[参数错误] number42值非法：{pcValue}")
                # 5. 远端服务器IP读取（number51）
                elif pcParam == "number51":
                    if pcValue == "1":
                        pass
                # 5. 远端服务器IP设置（number52）
                elif pcParam == "number52":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 支持两种格式：整数(如16843009)或IP字符串(如"192.168.1.1")
                                ip_val = 0
                                pcValue_str = str(pcValue).strip()
                                ip_val = int(pcValue_str)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"remoteip", float(ip_val))
                                        if ret == 0:
                                            logger.info(f"[remoteip] 写入成功: {ip_val} (0x{ip_val:08X})")
                                        else:
                                            logger.warning(f"[remoteip] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[remoteip] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取remoteip
                                WebCtl["web_para_change"] = 5  # 5 = remoteip
                                logger.info(f"[remoteip] 已设置参数修改标志位 WebCtl[web_para_change]=5")
                            except ValueError:
                                logger.warning(f"[参数错误] number52值非法：{pcValue}")
                # 6. 直行减速度读取（number61）
                elif pcParam == "number61":
                    if pcValue == "1":
                        pass
                # 6. 直行减速度设置（number62）
                elif pcParam == "number62":
                    # 模仿横行加速度设置修改直行减速度设置
                    if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                        try:
                            data = int(pcValue)
                            new_run_a2 = data / 10.0
                            # 写入JSON文件
                            if param_set_lib:
                                try:
                                    config_file = CONFIG_FILE.encode('utf-8')
                                    ret = param_set_lib.Write_Data_To_Json(config_file, b"run_a2", float(new_run_a2))
                                    if ret == 0:
                                        logger.info(f"[run_a2] 写入成功: {new_run_a2}")
                                    else:
                                        logger.warning(f"[run_a2] 写入失败: {ret}")
                                except Exception as e:
                                    logger.error(f"[run_a2] 调用C接口失败: {e}")
                            # 设置参数修改标志位，通知main.c重新读取run_a2
                            WebCtl["web_para_change"] = 6  # 6 = run_a2
                            logger.info(f"[run_a2] 已设置参数修改标志位 WebCtl[web_para_change]=6")
                        except ValueError:
                            logger.warning(f"[参数错误] number62值非法：{pcValue}")
                # 7. 横行减速度读取（number71）
                elif pcParam == "number71":
                    if pcValue == "1":
                        pass
                # 7. 横行减速度设置（number72）
                elif pcParam == "number72":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 模仿直行减速度设置修改横行减速度设置
                                data = int(pcValue)
                                new_runH_a2 = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_a2", float(new_runH_a2))
                                        if ret == 0:
                                            logger.info(f"[runH_a2] 写入成功: {new_runH_a2}")
                                        else:
                                            logger.warning(f"[runH_a2] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_a2] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_a2
                                WebCtl["web_para_change"] = 7  # 7 = runH_a2
                                logger.info(f"[runH_a2] 已设置参数修改标志位 WebCtl[web_para_change]=7")
                            except ValueError:
                                logger.warning(f"[参数错误] number72值非法：{pcValue}")
                # 8. 切直行电机旋转圈数读取（number81）
                elif pcParam == "number81":
                    if pcValue == "1":
                        pass
                # 8. 切直行电机旋转圈数设置（number82）
                elif pcParam == "number82":
                    # 模仿切横行电机旋转参数设置修改切直行电机旋转圈数
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"flex_SD", float(data))
                                        if ret == 0:
                                            logger.info(f"[flex_SD] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[flex_SD] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[flex_SD] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取flex_SD
                                WebCtl["web_para_change"] = 8  # 8 = flex_SD
                                logger.info(f"[flex_SD] 已设置参数修改标志位 WebCtl[web_para_change]=8")
                            except ValueError:
                                logger.warning(f"[参数错误] number82值非法：{pcValue}")
                # 9. 远端接收端口号读取（number91）
                elif pcParam == "number91":
                    if pcValue == "1":
                        pass
                # 9. 远端接收端口号设置（number92）
                elif pcParam == "number92":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"udp_rev_port", float(data))
                                        if ret == 0:
                                            logger.info(f"[udp_rev_port] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[udp_rev_port] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[udp_rev_port] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取udp_rev_port
                                WebCtl["web_para_change"] = 9  # 9 = udp_rev_port
                                logger.info(f"[udp_rev_port] 已设置参数修改标志位 WebCtl[web_para_change]=9")
                            except ValueError:
                                logger.warning(f"[参数错误] number92值非法：{pcValue}")
                # 10. 直行定位速度读取（number101）
                elif pcParam == "number101":
                    if pcValue == "1":
                        pass
                # 10. 直行定位速度设置（number102）
                elif pcParam == "number102":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_runZ_mix_adc = data / 10000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runZ_mix_adc", float(new_runZ_mix_adc))
                                        if ret == 0:
                                            logger.info(f"[runZ_mix_adc] 写入成功: {new_runZ_mix_adc}")
                                        else:
                                            logger.warning(f"[runZ_mix_adc] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runZ_mix_adc] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runZ_mix_adc
                                WebCtl["web_para_change"] = 10  # 10 = runZ_mix_adc
                                logger.info(f"[runZ_mix_adc] 已设置参数修改标志位 WebCtl[web_para_change]=10")
                            except ValueError:
                                logger.warning(f"[参数错误] number102值非法：{pcValue}")
                # 11. 横行定位速度读取（number111）
                elif pcParam == "number111":
                    if pcValue == "1":
                        pass
                # 11. 横行定位速度设置（number112）
                elif pcParam == "number112":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_runH_mix_adc = data / 10000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_mix_adc", float(new_runH_mix_adc))
                                        if ret == 0:
                                            logger.info(f"[runH_mix_adc] 写入成功: {new_runH_mix_adc}")
                                        else:
                                            logger.warning(f"[runH_mix_adc] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_mix_adc] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_mix_adc
                                WebCtl["web_para_change"] = 11  # 11 = runH_mix_adc
                                logger.info(f"[runH_mix_adc] 已设置参数修改标志位 WebCtl[web_para_change]=11")
                            except ValueError:
                                logger.warning(f"[参数错误] number112值非法：{pcValue}")
                # 12. 举起脉冲数读取（number121）
                elif pcParam == "number121":
                    if pcValue == "1":
                        pass
                # 12. 举起脉冲数设置（number122）
                elif pcParam == "number122":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"flex_SD_put", float(data))
                                        if ret == 0:
                                            logger.info(f"[flex_SD_put] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[flex_SD_put] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[flex_SD_put] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取flex_SD_put
                                WebCtl["web_para_change"] = 12  # 12 = flex_SD_put
                                logger.info(f"[flex_SD_put] 已设置参数修改标志位 WebCtl[web_para_change]=12")
                            except ValueError:
                                logger.warning(f"[参数错误] number122值非法：{pcValue}")
                # 13. 远端上传端口号读取（number13）
                elif pcParam == "number13":
                    if pcValue == "1":
                        pass
                # 13. 远端上传端口号设置（number132）
                elif pcParam == "number132":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"udp_demo_port", float(data))
                                        if ret == 0:
                                            logger.info(f"[udp_demo_port] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[udp_demo_port] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[udp_demo_port] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取udp_demo_port
                                WebCtl["web_para_change"] = 13  # 13 = udp_demo_port
                                logger.info(f"[udp_demo_port] 已设置参数修改标志位 WebCtl[web_para_change]=13")
                            except ValueError:
                                logger.warning(f"[参数错误] number132值非法：{pcValue}")
                # 14. 直行点动转速读取（number141）
                elif pcParam == "number141":
                    if pcValue == "1":
                        pass
                # 14. 直行点动转速设置（number142）
                elif pcParam == "number142":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_speedS = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"speedS", float(new_speedS))
                                        if ret == 0:
                                            logger.info(f"[speedS] 写入成功: {new_speedS}")
                                        else:
                                            logger.warning(f"[speedS] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[speedS] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取speedS
                                WebCtl["web_para_change"] = 14  # 14 = speedS
                                logger.info(f"[speedS] 已设置参数修改标志位 WebCtl[web_para_change]=14")
                            except ValueError:
                                logger.warning(f"[参数错误] number142值非法：{pcValue}")
                # 15. 横行点动转速读取（number151）
                elif pcParam == "number151":
                    if pcValue == "1":
                        pass
                # 15. 横行点动转速设置（number152）
                elif pcParam == "number152":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_speedC = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"speedC", float(new_speedC))
                                        if ret == 0:
                                            logger.info(f"[speedC] 写入成功: {new_speedC}")
                                        else:
                                            logger.warning(f"[speedC] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[speedC] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取speedC
                                WebCtl["web_para_change"] = 15  # 15 = speedC
                                logger.info(f"[speedC] 已设置参数修改标志位 WebCtl[web_para_change]=15")
                            except ValueError:
                                logger.warning(f"[参数错误] number152值非法：{pcValue}")
                # 16. RFID参数读取（number161）
                elif pcParam == "number161":
                    if pcValue == "1":
                        with show_data_lock:
                          pass

                # 16. RFID参数设置（number162）
                elif pcParam == "number162":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 支持两种格式：整数(如16843009)或IP字符串(如"192.168.1.1")
                                id_val = 0
                                pcValue_str = str(pcValue).strip()
                                id_val = int(pcValue_str)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"TP_sacn_point", float(id_val))
                                        if ret == 0:
                                            logger.info(f"[remoteip] 写入成功: {id_val} (0x{id_val:08X})")
                                        else:
                                            logger.warning(f"[remoteip] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[remoteip] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取remoteip
                                WebCtl["web_para_change"] = 47  # 5 = remoteip
                                logger.info(f"[remoteip] 已设置参数修改标志位 WebCtl[web_para_change]=47")
                            except ValueError:
                                logger.warning(f"[参数错误] number52值非法：{pcValue}")
                # 17. 跑Java脚本/接rcs系统读取（number171）
                elif pcParam == "number171":
                    if pcValue == "1":
                       pass
                # 17. 跑Java脚本/接rcs系统设置（number172）
                elif pcParam == "number172":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"flex_s_omore", float(data))
                                        if ret == 0:
                                            logger.info(f"[flex_s_omore] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[flex_s_omore] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[flex_s_omore] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取flex_s_omore
                                WebCtl["web_para_change"] = 16  # 16 = flex_s_omore
                                logger.info(f"[flex_s_omore] 已设置参数修改标志位 WebCtl[web_para_change]=16")
                            except ValueError:
                                logger.warning(f"[参数错误] number172值非法：{pcValue}")
                # 18. 直行最大速度读取（number181）
                elif pcParam == "number181":
                    if pcValue == "1":
                        pass
                # 18. 直行最大速度设置（number182）
                elif pcParam == "number182":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_run_Vmax = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"run_Vmax", float(new_run_Vmax))
                                        if ret == 0:
                                            logger.info(f"[run_Vmax] 写入成功: {new_run_Vmax}")
                                        else:
                                            logger.warning(f"[run_Vmax] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[run_Vmax] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取run_Vmax
                                WebCtl["web_para_change"] = 17  # 17 = run_Vmax
                                logger.info(f"[run_Vmax] 已设置参数修改标志位 WebCtl[web_para_change]=17")
                            except ValueError:
                                logger.warning(f"[参数错误] number182值非法：{pcValue}")
                # 19. 横行最大速度读取（number191）
                elif pcParam == "number191":
                    if pcValue == "1":
                        pass
                # 19. 横行最大速度设置（number192）
                elif pcParam == "number192":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_runH_Vmax = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_Vmax", float(new_runH_Vmax))
                                        if ret == 0:
                                            logger.info(f"[runH_Vmax] 写入成功: {new_runH_Vmax}")
                                        else:
                                            logger.warning(f"[runH_Vmax] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_Vmax] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_Vmax
                                WebCtl["web_para_change"] = 18  # 18 = runH_Vmax
                                logger.info(f"[runH_Vmax] 已设置参数修改标志位 WebCtl[web_para_change]=18")
                            except ValueError:
                                logger.warning(f"[参数错误] number192值非法：{pcValue}")
                # 21. 是否开启提升机检测读取（number211）
                elif pcParam == "number211":
                    if pcValue == "1":
                        pass
                # 21. 是否开启提升机检测设置（number212）
                elif pcParam == "number212":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"flex_Up_DD", float(data))
                                        if ret == 0:
                                            logger.info(f"[flex_Up_DD] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[flex_Up_DD] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[flex_Up_DD] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取flex_Up_DD
                                WebCtl["web_para_change"] = 19  # 19 = flex_Up_DD
                                logger.info(f"[flex_Up_DD] 已设置参数修改标志位 WebCtl[web_para_change]=19")
                            except ValueError:
                                logger.warning(f"[参数错误] number212值非法：{pcValue}")
                # 22. 直行编码器容差值读取（number221）
                elif pcParam == "number221":
                    if pcValue == "1":
                        pass
                # 22. 直行编码器容差值设置（number222）
                elif pcParam == "number222":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"DvalueS", float(data))
                                        if ret == 0:
                                            logger.info(f"[DvalueS] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[DvalueS] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[DvalueS] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取DvalueS
                                WebCtl["web_para_change"] = 20  # 20 = DvalueS
                                logger.info(f"[DvalueS] 已设置参数修改标志位 WebCtl[web_para_change]=20")
                            except ValueError:
                                logger.warning(f"[参数错误] number222值非法：{pcValue}")
                # 23. 横行编码器容差值读取（number231）
                elif pcParam == "number231":
                    if pcValue == "1":
                        pass
                # 23. 横行编码器容差值设置（number232）
                elif pcParam == "number232":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"DvalueC", float(data))
                                        if ret == 0:
                                            logger.info(f"[DvalueC] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[DvalueC] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[DvalueC] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取DvalueC
                                WebCtl["web_para_change"] = 21  # 21 = DvalueC
                                logger.info(f"[DvalueC] 已设置参数修改标志位 WebCtl[web_para_change]=21")
                            except ValueError:
                                logger.warning(f"[参数错误] number232值非法：{pcValue}")
                # 25. RFID扫码矫正读取（number251）
                elif pcParam == "number251":
                    if pcValue == "1":
                        pass
                # 25. RFID扫码矫正设置（number252）
                elif pcParam == "number252":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_jiaozheng = data / 10.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"jiaozheng", float(new_jiaozheng))
                                        if ret == 0:
                                            logger.info(f"[jiaozheng] 写入成功: {new_jiaozheng}")
                                        else:
                                            logger.warning(f"[jiaozheng] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[jiaozheng] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取jiaozheng
                                WebCtl["web_para_change"] = 22  # 22 = jiaozheng
                                logger.info(f"[jiaozheng] 已设置参数修改标志位 WebCtl[web_para_change]=22")
                            except ValueError:
                                logger.warning(f"[参数错误] number252值非法：{pcValue}")
                # 26. 直行编码器系数读取（number261）
                elif pcParam == "number261":
                    if pcValue == "1":
                        pass
                # 26. 直行编码器系数设置（number262）
                elif pcParam == "number262":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(round(float(pcValue)))  # 先转float再round消除精度问题
                                new_pos_k = data / 100000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"pos_k", float(new_pos_k))
                                        if ret == 0:
                                            logger.info(f"[pos_k] 写入成功: {new_pos_k}")
                                        else:
                                            logger.warning(f"[pos_k] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[pos_k] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取pos_k
                                WebCtl["web_para_change"] = 23  # 23 = pos_k
                                logger.info(f"[pos_k] 已设置参数修改标志位 WebCtl[web_para_change]=23")
                            except ValueError:
                                logger.warning(f"[参数错误] number262值非法：{pcValue}")
                # 27. 横行编码器系数读取（number271）
                elif pcParam == "number271":
                    if pcValue == "1":
                        pass
                # 27. 横行编码器系数设置（number272）
                elif pcParam == "number272":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(round(float(pcValue)))  # 先转float再round消除精度问题
                                new_pos_k_H = data / 100000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"pos_k_H", float(new_pos_k_H))
                                        if ret == 0:
                                            logger.info(f"[pos_k_H] 写入成功: {new_pos_k_H}")
                                        else:
                                            logger.warning(f"[pos_k_H] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[pos_k_H] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取pos_k_H
                                WebCtl["web_para_change"] = 24  # 24 = pos_k_H
                                logger.info(f"[pos_k_H] 已设置参数修改标志位 WebCtl[web_para_change]=24")
                            except ValueError:
                                logger.warning(f"[参数错误] number272值非法：{pcValue}")
                # 29. 直行重载位移系数读取（number291）
                elif pcParam == "number291":
                    if pcValue == "1":
                        pass
                # 29. 直行重载位移系数设置（number292）
                elif pcParam == "number292":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_runZ_s0 = data / 10000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runZ_s0", float(new_runZ_s0))
                                        if ret == 0:
                                            logger.info(f"[runZ_s0] 写入成功: {new_runZ_s0}")
                                        else:
                                            logger.warning(f"[runZ_s0] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runZ_s0] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runZ_s0
                                WebCtl["web_para_change"] = 26  # 26 = runZ_s0
                                logger.info(f"[runZ_s0] 已设置参数修改标志位 WebCtl[web_para_change]=26")
                            except ValueError:
                                logger.warning(f"[参数错误] number292值非法：{pcValue}")
                # 30. 横行重载系数读取（number301）
                elif pcParam == "number301":
                    if pcValue == "1":
                        pass
                # 30. 横行重载系数设置（number302）
                elif pcParam == "number302":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                new_runH_s0 = data / 10000.0
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_s0", float(new_runH_s0))
                                        if ret == 0:
                                            logger.info(f"[runH_s0] 写入成功: {new_runH_s0}")
                                        else:
                                            logger.warning(f"[runH_s0] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_s0] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_s0
                                WebCtl["web_para_change"] = 27  # 27 = runH_s0
                                logger.info(f"[runH_s0] 已设置参数修改标志位 WebCtl[web_para_change]=27")
                            except ValueError:
                                logger.warning(f"[参数错误] number302值非法：{pcValue}")
                  # 31. 顶升电机最大转速读取（number311）
                elif pcParam == "number311":
                    if pcValue == "1":
                        pass
                # 31. 顶升电机最大转速设置（number312）
                elif pcParam == "number312":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                data = int(pcValue)
                                # 写入JSON文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"runH_s", float(data))
                                        if ret == 0:
                                            logger.info(f"[runH_s] 写入成功: {data}")
                                        else:
                                            logger.warning(f"[runH_s] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[runH_s] 调用C接口失败: {e}")
                                # 设置参数修改标志位，通知main.c重新读取runH_s
                                WebCtl["web_para_change"] = 28  # 28 = runH_s
                                logger.info(f"[runH_s] 已设置参数修改标志位 WebCtl[web_para_change]=28")
                            except ValueError:
                                logger.warning(f"[参数错误] number312值非法：{pcValue}")
                # 32. 直行目标距离设置（number321）
                elif pcParam == "number321":
                    try:
                        logger.info("直行目标距离设置（number321）---------------")
                    except ValueError:
                        logger.warning(f"[参数错误] number401值非法：{pcValue}")
                # 33. 直行驱动轮编码器读取（number033）
                elif pcParam == "number033":
                    if pcValue == "1":
                        logger.info("直行驱动轮编码器读取（number033）-------")
                # 34. 直行驱动轮脉冲修正系数读取（number034）
                elif pcParam == "number034":
                    if pcValue == "1":
                        logger.info("直行驱动轮脉冲修正系数读取（number034）---------")
                # 35. 直行驱动轮脉冲修正系数设置（number352）
                elif pcParam == "number352":
                    if WebCtl["web_mode"] == 0:  # 手动模式
                        try:
                            logger.info("直行驱动轮脉冲修正系数设置（number352）----------")
                        except ValueError:
                            logger.warning(f"[参数错误] number352值非数字：{pcValue}")
                        except Exception as e:
                            # 捕获其他未知异常，防止程序崩溃
                            logger.error(f"[系统错误] number352设置失败：{str(e)}")
                # 36. 横行目标距离设置（number361）
                elif pcParam == "number361":
                    try:
                        logger.info("横行目标距离设置（number361）---------------")
                    except ValueError:
                        logger.warning(f"[参数错误] number361值非法：{pcValue}")
                # 37. 横行驱动轮编码器读取（number037）
                elif pcParam == "number037":
                    if pcValue == "1":
                        logger.info("横行驱动轮编码器读取（number037）---------------")
                # 38. 横行驱动轮脉冲修正系数读取（number038）
                elif pcParam == "number038":
                    if pcValue == "1":
                        logger.info("横行驱动轮脉冲修正系数读取（number038）---------------")
                # 39. 横行驱动轮脉冲修正系数设置（number392）
                elif pcParam == "number392":
                    if WebCtl["web_mode"] == 0:  # 手动模式
                        try:
                            logger.info("横行驱动轮脉冲修正系数设置（number392）---------------")
                        except ValueError:
                            logger.warning(f"[参数错误] number392值非法：{pcValue}")
                # 40. 取放货次数读取（number040）
                elif pcParam == "number040":
                    if pcValue == "1":
#                        pass
                         logger.info("取放货次数读取（number040）---------------")
                # 41. 直行里程读取（number041）
                elif pcParam == "number041":
                    if pcValue == "1":
                        logger.info("直行里程读取（number041）---------------")
                # 42. 横行里程读取（number042）
                elif pcParam == "number042":
                    if pcValue == "1":
                        logger.info("横行里程读取（number042）---------------")
                # 43. 直行-横行切换次数读取（number043）
                elif pcParam == "number043":
                    if pcValue == "1":
#                        pass
                         logger.info("直行-横行切换次数读取（number043）---------------")
                # 44. 直行-举起切换次数读取（number044）
                elif pcParam == "number044":
                    if pcValue == "1":
#                        pass
                         logger.info("直行-举起切换次数读取（number044）---------------")
                # 45. 横行-举起切换次数读取（number045）
                elif pcParam == "number045":
                    if pcValue == "1":
#                        pass
                         logger.info("横行-举起切换次数读取（number045）---------------")
                # 46. 顶升编码器读取（number046）
                elif pcParam == "number046":
                    if pcValue == "1":
#                        pass
                         logger.info("顶升编码器读取（number046）---------------")
                # 急停
                elif pcParam == "jiting":
                    WebCtl["stop"] = val
                # 模式
                elif pcParam == "moshi":
                    WebCtl["mode"] = val
                # 激活
                elif pcParam == "jihuo":
                    if WebCtl["web_mode"] == 0:
                        WebCtl["activate"] = val
                # 复位
                elif pcParam == "fuwei":
                    WebCtl["reset"] = val
                # 接收网页遍历开关请求。
                elif pcParam == "traverse_start":
                    WebCtl["traverse_start"] = val
                    logger.info(f'[WebCtl] traverse_start={WebCtl["traverse_start"]}')
                # 运动控制
                elif pcParam in ["forward", "left", "right", "back", "hengxing", "zhixing", "juqi", "dingwei"]:
                    if WebCtl["web_mode"] == 0 and WebCtl["web_stop"] == 0:
                        if pcParam == "forward": WebCtl["Sforward"] = val
                        elif pcParam == "left": WebCtl["Cleft"] = val
                        elif pcParam == "right": WebCtl["Cright"] = val
                        elif pcParam == "back": WebCtl["Sback"] = val
                        elif pcParam == "hengxing": WebCtl["cross"] = val
                        elif pcParam == "zhixing": WebCtl["straight"] = val
                        elif pcParam == "juqi": WebCtl["up"] = val
                        elif pcParam == "dingwei": 
                            WebCtl["location"] = val

                # 拨叉与伸叉控制
                elif pcParam in ["Bleftup", "Bleftdown", "Brightup", "Brightdown", "Bchushi", "Sleft", "Sright", "Schushi"]:
                    if WebCtl["web_mode"] == 0 and WebCtl["web_stop"] == 0:
                        if pcParam == "Bleftup": WebCtl["leftup"] = val
                        elif pcParam == "Bleftdown": WebCtl["leftdown"] = val
                        elif pcParam == "Brightup": WebCtl["rightup"] = val
                        elif pcParam == "Brightdown": WebCtl["rightdown"] = val
                        elif pcParam == "Bchushi": 
                            with show_data_lock:
                                if show_data[22] == 1: WebCtl["lever_init"] = val
                        elif pcParam == "Sleft": WebCtl["tleft"] = val
                        elif pcParam == "Sright": WebCtl["tright"] = val
                        elif pcParam == "Schushi": 
                            WebCtl["telescope_init"] = val
                            with show_data_lock:
                                show_data[17] = val
                # 网络配置
                elif pcParam in ["TcpS", "TcpC", "UDP"]:
                    if WebCtl["web_mode"] == 0:
                        if pcParam == "TcpS":
                            if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                                try:
                                    if val:
                                        if show_data[24] != 1:                            
                                            # 写入JSON文件
                                            if param_set_lib: 
                                                try:
                                                    config_file = CONFIG_FILE.encode('utf-8')
                                                    ret = param_set_lib.Write_Data_To_Json(config_file, b"TCP_UDP_type", float(0))
                                                    if ret == 0:
                                                        logger.info(f"[TCP_UDP_type] 写入成功: {0}")
                                                    else:
                                                        logger.warning(f"[TCP_UDP_type] 写入失败: {ret}")
                                                except Exception as e:
                                                    logger.error(f"[TCP_UDP_type] 调用C接口失败: {e}")
                                    # 设置参数修改标志位，通知main.c重新读取TCP_UDP_type
                                    WebCtl["web_para_change"] = 48  # 48 = TCP_UDP_type
                                    logger.info(f"[TCP_UDP_type] 已设置参数修改标志位 WebCtl[web_para_change]=48")
                                except ValueError:
                                    logger.warning(f"[参数错误] number252值非法：{pcValue}")
                        elif pcParam == "TcpC":
                            if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                                try:
                                    if val:
                                        if show_data[25] != 1:                            
                                            # 写入JSON文件
                                            if param_set_lib: 
                                                try:
                                                    config_file = CONFIG_FILE.encode('utf-8')
                                                    ret = param_set_lib.Write_Data_To_Json(config_file, b"TCP_UDP_type", float(2))
                                                    if ret == 0:
                                                        logger.info(f"[TCP_UDP_type] 写入成功: {1}")
                                                    else:
                                                        logger.warning(f"[TCP_UDP_type] 写入失败: {ret}")
                                                except Exception as e:
                                                    logger.error(f"[TCP_UDP_type] 调用C接口失败: {e}")
                                    # 设置参数修改标志位，通知main.c重新读取TCP_UDP_type
                                    WebCtl["web_para_change"] = 48  # 48 = TCP_UDP_type
                                    logger.info(f"[TCP_UDP_type] 已设置参数修改标志位 WebCtl[web_para_change]=48")
                                except ValueError:
                                    logger.warning(f"[参数错误] number252值非法：{pcValue}")
                        elif pcParam == "UDP":
                            if val:                                    
                                WebCtl["udp"] = 1
                                WebCtl["server"] = 0
                                WebCtl["client"] = 0
                            else:
                                WebCtl["udp"] = 0
                                
                
                # 按钮开关：直行矫正、横行矫正、直行防撞、横行防撞、工厂测试模式、数孔定位
                elif pcParam == "StraightCorrection":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 0)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 0)   # 关闭 Bit0
                                logger.info(f'StraightCorrection={val}')
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"ZCorrection_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[ZCorrection_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[ZCorrection_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[ZCorrection_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 41
                                logger.info(f"[ZCorrection_mode] 已设置标志位 web_para_change=41")
                            except ValueError:
                                logger.warning(f"[参数错误] ZCorrection_mode 值非法：{pcValue}")
                elif pcParam == "TransverseCorrection":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 1)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 1)   # 关闭 Bit0
                               
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"HCorrection_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[HCorrection_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[HCorrection_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[HCorrection_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 42
                                logger.info(f"[HCorrection_mode] 已设置标志位 web_para_change=42")
                            except ValueError:
                                logger.warning(f"[参数错误] HCorrection_mode 值非法：{pcValue}")
                elif pcParam == "ZCollisionSwitch":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 2)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 2)   # 关闭 Bit0
                  
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"ZCollision_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[ZCollision_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[ZCollision_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[ZCollision_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 43
                                logger.info(f"[ZCollision_mode] 已设置标志位 web_para_change=43")
                            except ValueError:
                                logger.warning(f"[参数错误] ZCollision_mode 值非法：{pcValue}")
                elif pcParam == "HCollisionSwitch":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 3)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 3)   # 关闭 Bit0
                  
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"HCollision_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[HCollision_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[HCollision_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[HCollision_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 44
                                logger.info(f"[HCollision_mode] 已设置标志位 web_para_change=44")
                            except ValueError:
                                logger.warning(f"[参数错误] HCollision_mode 值非法：{pcValue}")
                elif pcParam == "Factorytest":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 4)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 4)   # 关闭 Bit0
                  
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"factorytest_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[factorytest_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[factorytest_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[factorytest_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 45
                                logger.info(f"[factorytest_mode] 已设置标志位 web_para_change=45")
                            except ValueError:
                                logger.warning(f"[参数错误] factorytest_mode 值非法：{pcValue}")
                elif pcParam == "HolePositioning":
                    with show_data_lock:
                        if show_data[30] == 0:  # 手动模式，用main.c上传的show_data作判断
                            try:
                                # 转换值
                                val = int(pcValue)
                                
                                # ======================
                                # 正确：设置直行矫正标志
                                # ======================
                                # if val:
                                #     show_data[250] |= (1 << 5)    # 打开 Bit0
                                # else:
                                #     show_data[250] &= ~(1 << 5)   # 关闭 Bit0
                  
                                # 写入配置文件
                                if param_set_lib:
                                    try:
                                        config_file = CONFIG_FILE.encode('utf-8')
                                        # 写入正确的变量 val
                                        ret = param_set_lib.Write_Data_To_Json(config_file, b"shukong_mode", float(val))                            
                                        if ret == 0:
                                            logger.info(f"[shukong_mode] 写入成功: {val}")
                                        else:
                                            logger.warning(f"[shukong_mode] 写入失败: {ret}")
                                    except Exception as e:
                                        logger.error(f"[shukong_mode] 调用C接口失败: {e}")
                                # 通知主程序参数变更
                                WebCtl["web_para_change"] = 46
                                logger.info(f"[shukong_mode] 已设置标志位 web_para_change=46")
                            except ValueError:
                                logger.warning(f"[参数错误] shukong_mode 值非法：{pcValue}")
            # 同步辅助变量
            WebCtl["web_mode"] = WebCtl["mode"]
            WebCtl["web_stop"] = WebCtl["stop"]

        # 发送数据到 main.c
        send_success = send_webctl_to_main()

        if(WebCtl["web_para_change"] != 0):
            WebCtl["web_para_change"] = 0


        with show_data_lock:
                pack_data = struct.pack('254B', *show_data)
        self.send_response(200)
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Content-Length', str(len(pack_data)))
        self.end_headers()
        self.wfile.write(pack_data)

    # 返回完整 show_data，供网页读取车辆坐标和遍历状态。
    def handle_upload_cgi(self):
        with show_data_lock:
            pack_data = struct.pack('254B', *show_data)
#            print(f'show_data[29]={show_data[29]}   show_data[31]={show_data[31]}')
        self.send_response(200)
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Content-Length', str(len(pack_data)))
        self.end_headers()
        self.wfile.write(pack_data)

    def handle_set_err_cgi(self, query):
        err_name = query.get('err', [None])[0]
        value = query.get('value', ['0'])[0]
        value = 1 if value == "1" else 0

        # if err_name and err_name in Err_Map:
        #     err_idx, bit_idx = Err_Map[err_name]
        #     response = {"status": "success", "err": err_name, "value": value}
        #     code = 200
        # else:
        response = {"status": "error", "msg": "无效的报警名称"}
        code = 400
            
        body = json.dumps(response).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

# ========== 启动服务 ==========
if __name__ == '__main__':
    HOST = '0.0.0.0'
    PORT = HTTP_PORT

    # 启动后台线程
    threading.Thread(target=receive_status_from_main, daemon=True).start()
    threading.Thread(target=keep_main_connection, daemon=True).start()
    
    server = ThreadingHTTPServer((HOST, PORT), RequestHandler)
    logger.info(f"启动 HTTP 服务器于 {HOST}:{PORT}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        logger.info("\n关闭服务器...")
        server.shutdown()
        with main_tcp_lock:
            if main_tcp_socket:
                main_tcp_socket.close()
