#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <shuttle_msgs/msg/shuttle_state.hpp>

#include "shuttle_fleet/local_state_protocol.h"

namespace {

using SteadyClock = std::chrono::steady_clock;
using SystemClock = std::chrono::system_clock;

// 获取当前 UTC 毫秒时间戳
int64_t now_utc_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               SystemClock::now().time_since_epoch())
        .count();
}

// 将任务来源编号转为英文标签（PES / SELF / NONE）
const char * task_source_label(uint8_t src) {
    switch (src) {
        case shuttle_msgs::msg::ShuttleState::TASK_SOURCE_PES:
            return "PES";
        case shuttle_msgs::msg::ShuttleState::TASK_SOURCE_SELF:
            return "SELF";
        default:
            return "NONE";
    }
}

// 将车辆运行状态编号转为中文显示文本
const char * car_state_label(uint8_t st) {
    switch (st) {
        case shuttle_msgs::msg::ShuttleState::CAR_STATE_READY:
            return "就绪";
        case shuttle_msgs::msg::ShuttleState::CAR_STATE_BUSY:
            return "任务中";
        case shuttle_msgs::msg::ShuttleState::CAR_STATE_CHARGING:
            return "充电中";
        case shuttle_msgs::msg::ShuttleState::CAR_STATE_CONTROL:
            return "手动/管制";
        case shuttle_msgs::msg::ShuttleState::CAR_STATE_ERROR:
            return "异常";
        default:
            return "未知";
    }
}

struct VehicleRecord {
    uint16_t board_id{0};
    bool is_self{false};
    uint8_t cur_x{0};
    uint8_t cur_y{0};
    uint8_t cur_z{0};
    bool has_trajectory{false};
    uint8_t start_x{0};
    uint8_t start_y{0};
    uint8_t start_z{0};
    uint8_t end_x{0};
    uint8_t end_y{0};
    uint8_t end_z{0};
    std::vector<std::array<uint8_t, 3>> path;
    uint8_t task_source{0};
    uint8_t car_state{0};
    uint8_t move_dir{0};
    uint8_t run_mode{0};
    bool is_moving{false};
    bool has_rack{false};
    bool has_error{false};
    uint8_t battery_pct{0};
    bool is_charging{false};
    SteadyClock::time_point last_rx_steady{};
    int64_t last_rx_utc_ms{0};
};

// 对字符串中的引号、反斜杠与换行符做 JSON 转义
std::string json_escape(const std::string & s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:   out += c;      break;
        }
    }
    return out;
}

// 判断单点坐标是否非零有效
bool is_valid_point(uint8_t x, uint8_t y, uint8_t z) {
    return (x != 0u || y != 0u || z != 0u);
}

// 规范化折线关键点列表（去重、限长，并在有轨迹且缺少折线点时回退为 start -> end 两点）
void finalize_vehicle_path(VehicleRecord & rec) {
    std::vector<std::array<uint8_t, 3>> cleaned;
    cleaned.reserve(rec.path.size());
    for (const auto & pt : rec.path) {
        if (!is_valid_point(pt[0], pt[1], pt[2])) {
            continue;
        }
        if (!cleaned.empty() && cleaned.back() == pt) {
            continue;
        }
        if (cleaned.size() < SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS) {
            cleaned.push_back(pt);
        } else {
            cleaned.back() = pt;
        }
    }

    if (!rec.has_trajectory) {
        rec.path.clear();
        return;
    }

    if (cleaned.size() >= 2 && cleaned.front() != cleaned.back()) {
        rec.path = std::move(cleaned);
        rec.start_x = rec.path.front()[0];
        rec.start_y = rec.path.front()[1];
        rec.start_z = rec.path.front()[2];
        rec.end_x = rec.path.back()[0];
        rec.end_y = rec.path.back()[1];
        rec.end_z = rec.path.back()[2];
        return;
    }

    rec.path.clear();
    if (is_valid_point(rec.start_x, rec.start_y, rec.start_z) &&
        is_valid_point(rec.end_x, rec.end_y, rec.end_z) &&
        (rec.start_x != rec.end_x || rec.start_y != rec.end_y || rec.start_z != rec.end_z)) {
        rec.path.push_back({rec.start_x, rec.start_y, rec.start_z});
        rec.path.push_back({rec.end_x, rec.end_y, rec.end_z});
    } else {
        rec.has_trajectory = false;
    }
}

// 将单台车辆状态序列化为 JSON 对象并追加到输出流
void append_vehicle_json(std::ostringstream & oss,
                         const VehicleRecord & v,
                         SteadyClock::time_point now_steady) {
    int64_t age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                         now_steady - v.last_rx_steady)
                         .count();
    if (age_ms < 0) {
        age_ms = 0;
    }

    oss << "{"
        << "\"board_id\":" << v.board_id << ","
        << "\"is_self\":" << (v.is_self ? "true" : "false") << ","
        << "\"cur_x\":" << static_cast<unsigned>(v.cur_x) << ","
        << "\"cur_y\":" << static_cast<unsigned>(v.cur_y) << ","
        << "\"cur_z\":" << static_cast<unsigned>(v.cur_z) << ","
        << "\"has_trajectory\":" << (v.has_trajectory ? "true" : "false") << ","
        << "\"start_x\":" << static_cast<unsigned>(v.start_x) << ","
        << "\"start_y\":" << static_cast<unsigned>(v.start_y) << ","
        << "\"start_z\":" << static_cast<unsigned>(v.start_z) << ","
        << "\"end_x\":" << static_cast<unsigned>(v.end_x) << ","
        << "\"end_y\":" << static_cast<unsigned>(v.end_y) << ","
        << "\"end_z\":" << static_cast<unsigned>(v.end_z) << ","
        << "\"path\":[";
    for (size_t i = 0; i < v.path.size(); ++i) {
        if (i > 0) {
            oss << ",";
        }
        oss << "[" << static_cast<unsigned>(v.path[i][0]) << ","
            << static_cast<unsigned>(v.path[i][1]) << ","
            << static_cast<unsigned>(v.path[i][2]) << "]";
    }
    oss << "],"
        << "\"task_source\":" << static_cast<unsigned>(v.task_source) << ","
        << "\"task_source_label\":\"" << task_source_label(v.task_source) << "\","
        << "\"car_state\":" << static_cast<unsigned>(v.car_state) << ","
        << "\"car_state_label\":\"" << car_state_label(v.car_state) << "\","
        << "\"move_dir\":" << static_cast<unsigned>(v.move_dir) << ","
        << "\"run_mode\":" << static_cast<unsigned>(v.run_mode) << ","
        << "\"is_moving\":" << (v.is_moving ? "true" : "false") << ","
        << "\"has_rack\":" << (v.has_rack ? "true" : "false") << ","
        << "\"has_error\":" << (v.has_error ? "true" : "false") << ","
        << "\"battery_pct\":" << static_cast<unsigned>(v.battery_pct) << ","
        << "\"is_charging\":" << (v.is_charging ? "true" : "false") << ","
        << "\"updated_at_ms\":" << v.last_rx_utc_ms << ","
        << "\"age_ms\":" << age_ms
        << "}";
}

// 循环发送完整字节流，直到全部写完或对端断开
bool send_all(int fd, const char * data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace

class ShuttleFleetNode : public rclcpp::Node {
public:

    // 初始化多车同步节点：读取参数、按需绑定默认楼层、启动收发线程与定时广播
    ShuttleFleetNode() : Node("shuttle_fleet_node") {

        // step 1: 声明并读取节点运行参数（通信端口、话题前缀、发布频率、超时阈值与 QoS）
        udp_bind_host_ = this->declare_parameter<std::string>("udp_bind_host", SHUTTLE_LOCAL_STATE_HOST);
        udp_port_ = static_cast<int>(this->declare_parameter<int>("udp_port", SHUTTLE_LOCAL_STATE_UDP_PORT));
        http_api_host_ = this->declare_parameter<std::string>("http_api_host", "127.0.0.1");
        http_api_port_ = static_cast<int>(this->declare_parameter<int>("http_api_port", 5001));

        topic_prefix_ = this->declare_parameter<std::string>("topic_prefix", "/shuttle");
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 5.0);
        peer_timeout_sec_ = this->declare_parameter<double>("peer_timeout_sec", 3.0);
        local_state_timeout_sec_ = this->declare_parameter<double>("local_state_timeout_sec", 2.0);
        default_board_id_ = static_cast<uint16_t>(this->declare_parameter<int>("default_board_id", 0));
        default_layer_ = static_cast<uint8_t>(this->declare_parameter<int>("default_layer", 0));
        qos_reliable_ = this->declare_parameter<bool>("qos_reliable", false);

        // step 2: 对频率和超时参数做上下限保护，防止非法配置导致忙等或误判离线
        if (publish_rate_hz_ < 1.0) {
            publish_rate_hz_ = 1.0;
        } else if (publish_rate_hz_ > 20.0) {
            publish_rate_hz_ = 20.0;
        }
        if (peer_timeout_sec_ < 0.5) {
            peer_timeout_sec_ = 0.5;
        }
        if (local_state_timeout_sec_ < 0.5) {
            local_state_timeout_sec_ = 0.5;
        }

        // step 3: 若配置了默认楼层（如无硬件联调），提前绑定对应楼层话题
        if (default_layer_ > 0) {
            switch_layer_locked(default_layer_);
        }

        // step 4: 启动本机 UDP 接收、HTTP 聚合服务以及定时 ROS 2 广播器
        start_udp_receiver();
        start_http_server();

        auto period_ms = std::chrono::milliseconds(
            static_cast<int64_t>(1000.0 / publish_rate_hz_));
        timer_ = this->create_wall_timer(
            period_ms, std::bind(&ShuttleFleetNode::on_timer, this));

        RCLCPP_INFO(
            this->get_logger(),
            "shuttle_fleet_node 已启动: UDP=%s:%d, API=http://%s:%d/fleet_state, "
            "prefix=%s, rate=%.1fHz, peer_timeout=%.1fs, qos=%s",
            udp_bind_host_.c_str(), udp_port_,
            http_api_host_.c_str(), http_api_port_,
            topic_prefix_.c_str(), publish_rate_hz_, peer_timeout_sec_,
            qos_reliable_ ? "RELIABLE" : "BEST_EFFORT");
    }

    // 释放节点资源：关闭监听 socket 唤醒阻塞线程并等待退出
    ~ShuttleFleetNode() override {
        // step 1: 置位停止标志并关闭 UDP/HTTP 监听句柄，打断阻塞等待
        stop_flag_.store(true);
        if (udp_fd_ >= 0) {
            shutdown(udp_fd_, SHUT_RDWR);
            close(udp_fd_);
            udp_fd_ = -1;
        }
        if (http_listen_fd_ >= 0) {
            shutdown(http_listen_fd_, SHUT_RDWR);
            close(http_listen_fd_);
            http_listen_fd_ = -1;
        }
        // step 2: 等待 UDP 和 HTTP 后台线程安全退出
        if (udp_thread_.joinable()) {
            udp_thread_.join();
        }
        if (http_thread_.joinable()) {
            http_thread_.join();
        }
    }

private:
    // 构造 ROS 2 话题 QoS 策略（默认 BestEffort 适配工业 Wi-Fi）
    rclcpp::QoS make_qos() const {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).durability_volatile();
        if (qos_reliable_) {
            qos.reliable();
        } else {
            qos.best_effort();
        }
        return qos;
    }

    // 根据楼层号拼接同层状态话题名（格式：<prefix>/layer_<z>/state）
    std::string make_layer_topic(uint8_t layer) const {
        std::string prefix = topic_prefix_;
        while (!prefix.empty() && prefix.back() == '/') {
            prefix.pop_back();
        }
        return prefix + "/layer_" + std::to_string(static_cast<unsigned>(layer)) + "/state";
    }

    // 动态切换同层发布/订阅话题并清空旧层他车缓存（须在 ROS 2 回调线程中调用）
    void switch_layer_locked(uint8_t new_layer) {
        if (new_layer == 0 || new_layer == active_layer_) {
            return;
        }

        const uint8_t old_layer = active_layer_;
        const std::string new_topic = make_layer_topic(new_layer);

        // step 1: 先注销旧楼层 Pub/Sub，防止换层瞬间旧层回调继续写入
        layer_sub_.reset();
        layer_pub_.reset();

        // step 2: 持锁更新当前楼层号、话题名，并清空旧楼层他车缓存
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            active_layer_ = new_layer;
            active_topic_ = new_topic;
            peers_.clear();
        }

        // step 3: 按新楼层话题重建发布者与订阅者，并记录切换日志
        auto qos = make_qos();
        layer_pub_ = this->create_publisher<shuttle_msgs::msg::ShuttleState>(new_topic, qos);
        layer_sub_ = this->create_subscription<shuttle_msgs::msg::ShuttleState>(
            new_topic,
            qos,
            std::bind(&ShuttleFleetNode::on_peer_state, this, std::placeholders::_1));

        if (old_layer == 0) {
            RCLCPP_INFO(this->get_logger(), "已绑定初始楼层 Z=%u -> %s",
                        static_cast<unsigned>(new_layer), new_topic.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "检测到换层 Z=%u -> Z=%u，已切换同层互订话题: %s",
                        static_cast<unsigned>(old_layer),
                        static_cast<unsigned>(new_layer),
                        new_topic.c_str());
        }
    }

    // ROS 2 订阅回调：接收同层他车状态消息并刷新本地缓存
    void on_peer_state(const shuttle_msgs::msg::ShuttleState::SharedPtr msg) {
        if (!msg || msg->board_id == 0) {
            return;
        }

        // step 1: 持锁过滤掉本车自身广播以及不属于当前楼层的残留消息
        std::lock_guard<std::mutex> lock(state_mutex_);
        const uint16_t my_id = self_has_data_ ? self_state_.board_id : default_board_id_;
        if (my_id != 0 && msg->board_id == my_id) {
            return;  // 过滤本车自身广播
        }
        if (active_layer_ > 0 && msg->cur_z != active_layer_) {
            return;  // 二次兜底：屏蔽异层残留包
        }

        // step 2: 将消息字段转存为本地车辆记录并打上接收时间戳
        VehicleRecord rec;
        rec.board_id = msg->board_id;
        rec.is_self = false;
        rec.cur_x = msg->cur_x;
        rec.cur_y = msg->cur_y;
        rec.cur_z = msg->cur_z;
        rec.has_trajectory = msg->has_trajectory;
        rec.start_x = msg->start_x;
        rec.start_y = msg->start_y;
        rec.start_z = msg->start_z;
        rec.end_x = msg->end_x;
        rec.end_y = msg->end_y;
        rec.end_z = msg->end_z;
        const size_t path_len = std::min(
            std::min(msg->path_x.size(), msg->path_y.size()),
            msg->path_z.size());
        if (path_len >= 2) {
            rec.path.reserve(std::min(path_len, static_cast<size_t>(SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS)));
            for (size_t i = 0; i < path_len; ++i) {
                rec.path.push_back({msg->path_x[i], msg->path_y[i], msg->path_z[i]});
            }
        }
        finalize_vehicle_path(rec);
        rec.task_source = msg->task_source;
        rec.car_state = msg->car_state;
        rec.move_dir = msg->move_dir;
        rec.run_mode = msg->run_mode;
        rec.is_moving = msg->is_moving;
        rec.has_rack = msg->has_rack;
        rec.has_error = msg->has_error;
        rec.battery_pct = msg->battery_pct;
        rec.is_charging = msg->is_charging;
        rec.last_rx_steady = SteadyClock::now();
        rec.last_rx_utc_ms = now_utc_ms();

        // step 3: 写入他车缓存表，首次发现该车时打印上线日志
        bool is_new = (peers_.find(rec.board_id) == peers_.end());
        peers_[rec.board_id] = rec;

        if (is_new) {
            RCLCPP_INFO(this->get_logger(),
                        "发现同层车辆 board_id=%u (位置 %u/%u/%u, 电量 %u%%)",
                        rec.board_id,
                        static_cast<unsigned>(rec.cur_x),
                        static_cast<unsigned>(rec.cur_y),
                        static_cast<unsigned>(rec.cur_z),
                        static_cast<unsigned>(rec.battery_pct));
        }
    }

    // 定时主任务：清理离线他车、检测楼层切换并对外广播本车状态
    void on_timer() {
        const auto now_steady = SteadyClock::now();
        VehicleRecord self_copy;
        bool self_online = false;
        uint8_t desired_layer = 0;
        std::vector<uint16_t> expired_peers;

        // step 1: 持锁读取本车最新状态，并同步清理超时未上报的离线他车
        {
            std::lock_guard<std::mutex> lock(state_mutex_);

            if (self_has_data_) {
                double self_age = std::chrono::duration<double>(
                                    now_steady - self_state_.last_rx_steady)
                                    .count();
                if (self_age <= local_state_timeout_sec_) {
                    self_online = true;
                    self_copy = self_state_;
                    if (self_state_.cur_z > 0) {
                        desired_layer = self_state_.cur_z;
                    }
                }
            }

            // 清理离线超时的同层他车
            for (auto it = peers_.begin(); it != peers_.end(); ) {
                double peer_age = std::chrono::duration<double>(
                                    now_steady - it->second.last_rx_steady)
                                    .count();
                if (peer_age > peer_timeout_sec_) {
                    expired_peers.push_back(it->first);
                    it = peers_.erase(it);
                } else {
                    ++it;
                }
            }
        }

        // step 2: 在锁外打印离线车辆日志，避免持锁执行日志输出
        for (uint16_t id : expired_peers) {
            RCLCPP_INFO(this->get_logger(), "同层车辆 board_id=%u 超时离线，已从缓存移除", id);
        }

        // step 3: 首次确定楼层或检测到换层时，动态切换 /shuttle/layer_<z>/state 话题
        if (desired_layer > 0 && desired_layer != active_layer_) {
            switch_layer_locked(desired_layer);
        }

        // step 4: 本车在线且楼层匹配时，将本车坐标、轨迹与状态广播到当前楼层话题
        if (self_online && layer_pub_ && self_copy.board_id != 0 &&
            self_copy.cur_z > 0 && self_copy.cur_z == active_layer_) {
            shuttle_msgs::msg::ShuttleState msg;
            msg.stamp = this->now();
            msg.board_id = self_copy.board_id;
            msg.cur_x = self_copy.cur_x;
            msg.cur_y = self_copy.cur_y;
            msg.cur_z = self_copy.cur_z;
            msg.has_trajectory = self_copy.has_trajectory;
            msg.start_x = self_copy.start_x;
            msg.start_y = self_copy.start_y;
            msg.start_z = self_copy.start_z;
            msg.end_x = self_copy.end_x;
            msg.end_y = self_copy.end_y;
            msg.end_z = self_copy.end_z;
            if (self_copy.has_trajectory && self_copy.path.size() >= 2) {
                msg.path_x.reserve(self_copy.path.size());
                msg.path_y.reserve(self_copy.path.size());
                msg.path_z.reserve(self_copy.path.size());
                for (const auto & pt : self_copy.path) {
                    msg.path_x.push_back(pt[0]);
                    msg.path_y.push_back(pt[1]);
                    msg.path_z.push_back(pt[2]);
                }
            }
            msg.task_source = self_copy.task_source;
            msg.car_state = self_copy.car_state;
            msg.move_dir = self_copy.move_dir;
            msg.run_mode = self_copy.run_mode;
            msg.is_moving = self_copy.is_moving;
            msg.has_rack = self_copy.has_rack;
            msg.has_error = self_copy.has_error;
            msg.battery_pct = self_copy.battery_pct;
            msg.is_charging = self_copy.is_charging;
            layer_pub_->publish(msg);
        }
    }

    // 创建并绑定本机 UDP 监听端口，启动后台收包线程
    void start_udp_receiver() {
        // step 1: 创建 UDP socket 并配置端口复用与 200ms 接收超时
        int fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) {
            RCLCPP_ERROR(this->get_logger(), "创建本机 UDP socket 失败: %s", strerror(errno));
            return;
        }

        int reuse = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 200000;  // 200ms 超时，确保退出响应快
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        // step 2: 绑定到本机指定地址和端口（默认 127.0.0.1:5002）
        struct sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(udp_port_));
        if (inet_pton(AF_INET, udp_bind_host_.c_str(), &addr.sin_addr) != 1) {
            RCLCPP_ERROR(this->get_logger(), "UDP 绑定地址非法: %s", udp_bind_host_.c_str());
            close(fd);
            return;
        }

        if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "绑定本机 UDP %s:%d 失败: %s",
                         udp_bind_host_.c_str(), udp_port_, strerror(errno));
            close(fd);
            return;
        }

        // step 3: 保存句柄并启动 UDP 接收线程
        udp_fd_ = fd;
        udp_thread_ = std::thread(&ShuttleFleetNode::udp_recv_loop, this);
    }

    // 后台循环接收本机 C 主控发来的 UDP 状态包（支持 v2 84B 完整折线及 v1 36B 兼容包）
    void udp_recv_loop() {
        uint8_t buf[256];
        while (!stop_flag_.load() && rclcpp::ok()) {
            // step 1: 阻塞读取一帧 UDP 数据，超时或信号中断则继续循环检查退出标志
            ssize_t n = recvfrom(udp_fd_, buf, sizeof(buf), 0, nullptr, nullptr);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                    continue;
                }
                if (stop_flag_.load()) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }

            // step 2: 校验包长、魔数和协议版本，兼容 v2 (84B) 与旧版 v1 (36B)
            const size_t rx_len = static_cast<size_t>(n);
            if (rx_len < SHUTTLE_LOCAL_STATE_V1_SIZE) {
                continue;
            }

            ShuttleLocalStatePacket pkt;
            std::memset(&pkt, 0, sizeof(pkt));
            std::memcpy(&pkt, buf, std::min(rx_len, sizeof(pkt)));
            if (pkt.magic != SHUTTLE_LOCAL_STATE_MAGIC) {
                continue;
            }
            const bool is_v2 = (pkt.version == SHUTTLE_LOCAL_STATE_VERSION &&
                                rx_len == sizeof(ShuttleLocalStatePacket));
            const bool is_v1 = (pkt.version == SHUTTLE_LOCAL_STATE_VERSION_V1 &&
                                rx_len == SHUTTLE_LOCAL_STATE_V1_SIZE);
            if (!is_v2 && !is_v1) {
                continue;
            }

            // step 3: 解包为本地记录并在锁内覆盖本车最新状态
            VehicleRecord rec;
            rec.board_id = (pkt.board_id != 0) ? pkt.board_id : default_board_id_;
            rec.is_self = true;
            rec.cur_x = pkt.cur_x;
            rec.cur_y = pkt.cur_y;
            rec.cur_z = pkt.cur_z;
            rec.has_trajectory = (pkt.has_trajectory != 0);
            rec.start_x = pkt.start_x;
            rec.start_y = pkt.start_y;
            rec.start_z = pkt.start_z;
            rec.end_x = pkt.end_x;
            rec.end_y = pkt.end_y;
            rec.end_z = pkt.end_z;
            if (is_v2 && rec.has_trajectory && pkt.waypoint_count >= 2) {
                const size_t wp_cnt = std::min(
                    static_cast<size_t>(pkt.waypoint_count),
                    static_cast<size_t>(SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS));
                rec.path.reserve(wp_cnt);
                for (size_t i = 0; i < wp_cnt; ++i) {
                    rec.path.push_back({pkt.waypoints[i].x, pkt.waypoints[i].y, pkt.waypoints[i].z});
                }
            }
            finalize_vehicle_path(rec);
            rec.task_source = pkt.task_source;
            rec.car_state = pkt.car_state;
            rec.move_dir = pkt.move_dir;
            rec.run_mode = pkt.run_mode;
            rec.is_moving = (pkt.is_moving != 0);
            rec.has_rack = (pkt.has_rack != 0);
            rec.has_error = (pkt.has_error != 0);
            rec.battery_pct = (pkt.battery_pct <= 100) ? pkt.battery_pct : 100;
            rec.is_charging = (pkt.is_charging != 0);
            rec.last_rx_steady = SteadyClock::now();
            rec.last_rx_utc_ms = (pkt.timestamp_ms != 0) ? static_cast<int64_t>(pkt.timestamp_ms)
                                                         : now_utc_ms();

            std::lock_guard<std::mutex> lock(state_mutex_);
            self_state_ = rec;
            self_has_data_ = true;
        }
    }

    // 创建并监听本机 HTTP 服务端口（默认 127.0.0.1:5001），启动接入线程
    void start_http_server() {
        // step 1: 创建 TCP socket 并配置端口复用与超时
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) {
            RCLCPP_ERROR(this->get_logger(), "创建本地 HTTP socket 失败: %s", strerror(errno));
            return;
        }

        int reuse = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 200000;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        // step 2: 绑定本机地址端口并开始监听
        struct sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(http_api_port_));
        if (inet_pton(AF_INET, http_api_host_.c_str(), &addr.sin_addr) != 1) {
            RCLCPP_ERROR(this->get_logger(), "HTTP 绑定地址非法: %s", http_api_host_.c_str());
            close(fd);
            return;
        }

        if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "绑定本地 HTTP %s:%d 失败: %s",
                         http_api_host_.c_str(), http_api_port_, strerror(errno));
            close(fd);
            return;
        }

        if (listen(fd, 16) < 0) {
            RCLCPP_ERROR(this->get_logger(), "监听本地 HTTP 端口失败: %s", strerror(errno));
            close(fd);
            return;
        }

        // step 3: 保存监听句柄并启动 HTTP 接入循环线程
        http_listen_fd_ = fd;
        http_thread_ = std::thread(&ShuttleFleetNode::http_accept_loop, this);
    }

    // 后台循环接收本机 HTTP 短连接并逐个分发处理
    void http_accept_loop() {
        while (!stop_flag_.load() && rclcpp::ok()) {
            int client_fd = accept(http_listen_fd_, nullptr, nullptr);
            if (client_fd < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                    continue;
                }
                if (stop_flag_.load()) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }

            handle_http_client(client_fd);
            close(client_fd);
        }
    }

    // 处理单次 HTTP 请求：解析路径，路由 /fleet_state 或 /health 并写回 JSON 响应
    void handle_http_client(int client_fd) {
        // step 1: 设置 500ms 读写超时并读取 HTTP 请求首行，提取方法与路径
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 500000;
        setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        char req_buf[1024];
        ssize_t n = recv(client_fd, req_buf, sizeof(req_buf) - 1, 0);
        if (n <= 0) {
            return;
        }
        req_buf[n] = '\0';

        std::string req_line(req_buf);
        auto line_end = req_line.find("\r\n");
        if (line_end != std::string::npos) {
            req_line.resize(line_end);
        }

        std::string method;
        std::string raw_target;
        {
            std::istringstream iss(req_line);
            iss >> method >> raw_target;
        }

        std::string path = raw_target;
        auto qpos = path.find('?');
        if (qpos != std::string::npos) {
            path = path.substr(0, qpos);
        }

        // step 2: 按请求路径生成对应的 JSON 响应体
        std::string status_line = "200 OK";
        std::string body;

        if (method == "GET" && (path == "/fleet_state" || path == "/")) {
            body = build_fleet_state_json();
        } else if (method == "GET" && path == "/health") {
            body = "{\"status\":\"ok\"}";
        } else {
            status_line = "404 Not Found";
            body = "{\"status\":\"error\",\"msg\":\"not found\"}";
        }

        // step 3: 拼装 HTTP/1.1 响应头与正文并完整发送给客户端
        std::ostringstream resp;
        resp << "HTTP/1.1 " << status_line << "\r\n"
             << "Content-Type: application/json; charset=utf-8\r\n"
             << "Cache-Control: no-store\r\n"
             << "Content-Length: " << body.size() << "\r\n"
             << "Connection: close\r\n\r\n"
             << body;

        const std::string out = resp.str();
        (void)send_all(client_fd, out.data(), out.size());
    }

    // 汇总当前楼层本车与所有在线他车状态，生成给 Web 热力图使用的 JSON 字符串
    std::string build_fleet_state_json() {
        const auto now_steady = SteadyClock::now();
        uint8_t layer_copy = 0;
        std::string topic_copy;
        bool self_online = false;
        VehicleRecord self_copy;
        std::vector<VehicleRecord> peers_copy;

        // step 1: 短暂持锁复制本车与未超时的他车列表，锁外再做排序与 JSON 拼接
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            layer_copy = active_layer_;
            topic_copy = active_topic_;

            if (self_has_data_) {
                double self_age = std::chrono::duration<double>(
                                    now_steady - self_state_.last_rx_steady)
                                    .count();
                if (self_age <= local_state_timeout_sec_) {
                    self_online = true;
                    self_copy = self_state_;
                }
            }

            peers_copy.reserve(peers_.size());
            for (const auto & kv : peers_) {
                double peer_age = std::chrono::duration<double>(
                                    now_steady - kv.second.last_rx_steady)
                                    .count();
                if (peer_age <= peer_timeout_sec_) {
                    peers_copy.push_back(kv.second);
                }
            }
        }

        // step 2: 合并本车与他车列表并排序，保证前端展示顺序稳定
        std::vector<VehicleRecord> vehicles;
        vehicles.reserve(peers_copy.size() + (self_online ? 1 : 0));
        if (self_online) {
            vehicles.push_back(self_copy);
        }
        for (const auto & p : peers_copy) {
            vehicles.push_back(p);
        }
        std::sort(vehicles.begin(), vehicles.end(),
                  [](const VehicleRecord & a, const VehicleRecord & b) {
                      if (a.is_self != b.is_self) {
                          return a.is_self;  // 本车排第一，其余按 board_id 升序
                      }
                      return a.board_id < b.board_id;
                  });

        // step 3: 拼装 JSON（包含当前楼层、本车、他车数组与合并后的全部车辆数组）
        std::ostringstream oss;
        oss << "{"
            << "\"status\":\"success\","
            << "\"active_layer\":" << static_cast<unsigned>(layer_copy) << ","
            << "\"topic\":\"" << json_escape(topic_copy) << "\","
            << "\"self_online\":" << (self_online ? "true" : "false") << ","
            << "\"self_board_id\":" << (self_online ? self_copy.board_id : default_board_id_) << ","
            << "\"peer_count\":" << peers_copy.size() << ","
            << "\"updated_at_ms\":" << now_utc_ms() << ","
            << "\"self\":";

        if (self_online) {
            append_vehicle_json(oss, self_copy, now_steady);
        } else {
            oss << "null";
        }

        oss << ",\"peers\":[";
        for (size_t i = 0; i < peers_copy.size(); ++i) {
            if (i > 0) {
                oss << ",";
            }
            append_vehicle_json(oss, peers_copy[i], now_steady);
        }

        oss << "],\"vehicles\":[";
        for (size_t i = 0; i < vehicles.size(); ++i) {
            if (i > 0) {
                oss << ",";
            }
            append_vehicle_json(oss, vehicles[i], now_steady);
        }
        oss << "]}";

        return oss.str();
    }

    // 参数
    std::string udp_bind_host_;
    int udp_port_{SHUTTLE_LOCAL_STATE_UDP_PORT};
    std::string http_api_host_;
    int http_api_port_{5001};
    std::string topic_prefix_;
    double publish_rate_hz_{5.0};
    double peer_timeout_sec_{3.0};
    double local_state_timeout_sec_{2.0};
    uint16_t default_board_id_{0};
    uint8_t default_layer_{0};
    bool qos_reliable_{false};

    // ROS 2 对象
    uint8_t active_layer_{0};
    std::string active_topic_;
    rclcpp::Publisher<shuttle_msgs::msg::ShuttleState>::SharedPtr layer_pub_;
    rclcpp::Subscription<shuttle_msgs::msg::ShuttleState>::SharedPtr layer_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 共享状态
    std::mutex state_mutex_;
    bool self_has_data_{false};
    VehicleRecord self_state_;
    std::map<uint16_t, VehicleRecord> peers_;

    // 网络线程
    std::atomic<bool> stop_flag_{false};
    int udp_fd_{-1};
    int http_listen_fd_{-1};
    std::thread udp_thread_;
    std::thread http_thread_;
};


int main(int argc, char ** argv) {
    signal(SIGPIPE, SIG_IGN);
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ShuttleFleetNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
