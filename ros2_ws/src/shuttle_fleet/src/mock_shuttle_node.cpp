#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <shuttle_msgs/msg/shuttle_state.hpp>

#include "shuttle_fleet/local_state_protocol.h"

namespace {

int64_t now_utc_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

}  // namespace

/**
 * @brief 单机多车联调仿真节点（正式实车运行不启动）
 *
 * 示例 1：模拟同层 PES 轨迹的 101 号车（蓝色轨迹）
 *   ros2 run shuttle_fleet mock_shuttle_node --ros-args \
 *     -p board_id:=101 -p layer:=1 -p start_x:=1 -p start_y:=1 \
 *     -p end_x:=1 -p end_y:=8 -p task_source:=1 -p battery_pct:=86
 *
 * 示例 2：模拟同层车端自主轨迹的 102 号车（橙色轨迹）
 *   ros2 run shuttle_fleet mock_shuttle_node --ros-args \
 *     -p board_id:=102 -p layer:=1 -p start_x:=2 -p start_y:=6 \
 *     -p end_x:=6 -p end_y:=6 -p task_source:=2 -p battery_pct:=64
 *
 * 示例 3：无硬件时假装本车 linux_shuttle 往 UDP 5002 喂本车数据
 *   ros2 run shuttle_fleet mock_shuttle_node --ros-args \
 *     -p board_id:=3 -p layer:=1 -p start_x:=3 -p start_y:=2 \
 *     -p end_x:=3 -p end_y:=7 -p task_source:=1 -p feed_local_udp:=true
 */
class MockShuttleNode : public rclcpp::Node {
public:
    MockShuttleNode() : Node("mock_shuttle_node") {
        board_id_ = static_cast<uint16_t>(this->declare_parameter<int>("board_id", 101));
        layer_ = static_cast<uint8_t>(this->declare_parameter<int>("layer", 1));
        start_x_ = static_cast<uint8_t>(this->declare_parameter<int>("start_x", 1));
        start_y_ = static_cast<uint8_t>(this->declare_parameter<int>("start_y", 1));
        end_x_ = static_cast<uint8_t>(this->declare_parameter<int>("end_x", 1));
        end_y_ = static_cast<uint8_t>(this->declare_parameter<int>("end_y", 8));
        task_source_ = static_cast<uint8_t>(this->declare_parameter<int>("task_source", 1));
        battery_pct_ = static_cast<uint8_t>(this->declare_parameter<int>("battery_pct", 85));
        has_rack_ = this->declare_parameter<bool>("has_rack", false);
        is_charging_ = this->declare_parameter<bool>("is_charging", false);
        step_interval_sec_ = this->declare_parameter<double>("step_interval_sec", 1.5);
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 5.0);
        topic_prefix_ = this->declare_parameter<std::string>("topic_prefix", "/shuttle");
        qos_reliable_ = this->declare_parameter<bool>("qos_reliable", false);
        feed_local_udp_ = this->declare_parameter<bool>("feed_local_udp", false);
        udp_host_ = this->declare_parameter<std::string>("udp_host", SHUTTLE_LOCAL_STATE_HOST);
        udp_port_ = static_cast<int>(this->declare_parameter<int>("udp_port", SHUTTLE_LOCAL_STATE_UDP_PORT));

        if (publish_rate_hz_ < 1.0) {
            publish_rate_hz_ = 1.0;
        }
        if (step_interval_sec_ < 0.2) {
            step_interval_sec_ = 0.2;
        }

        cur_x_ = start_x_;
        cur_y_ = start_y_;
        last_step_time_ = std::chrono::steady_clock::now();

        // 根据 feed_local_udp_ 决定工作模式：true 模拟本车底盘发 UDP 5002，false 模拟他车发 ROS 2 话题
        if (feed_local_udp_) {
            init_udp_sender();
        } else {
            bind_layer_publisher(layer_);
        }

        auto period_ms = std::chrono::milliseconds(
            static_cast<int64_t>(1000.0 / publish_rate_hz_));
        timer_ = this->create_wall_timer(
            period_ms, std::bind(&MockShuttleNode::on_timer, this));

        RCLCPP_INFO(
            this->get_logger(),
            "mock_shuttle_node 启动: board_id=%u, layer=%u, (%u,%u)->(%u,%u), "
            "task_source=%u, mode=%s",
            board_id_, static_cast<unsigned>(layer_),
            static_cast<unsigned>(start_x_), static_cast<unsigned>(start_y_),
            static_cast<unsigned>(end_x_), static_cast<unsigned>(end_y_),
            static_cast<unsigned>(task_source_),
            feed_local_udp_ ? "LOCAL_UDP_5002" : "ROS2_TOPIC");
    }

    ~MockShuttleNode() override {
        if (udp_fd_ >= 0) {
            close(udp_fd_);
            udp_fd_ = -1;
        }
    }

private:
    void init_udp_sender() {
        udp_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (udp_fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "mock 创建 UDP socket 失败");
            return;
        }
        std::memset(&udp_dst_, 0, sizeof(udp_dst_));
        udp_dst_.sin_family = AF_INET;
        udp_dst_.sin_port = htons(static_cast<uint16_t>(udp_port_));
        inet_pton(AF_INET, udp_host_.c_str(), &udp_dst_.sin_addr);
    }

    void bind_layer_publisher(uint8_t layer) {
        if (layer == 0 || layer == bound_layer_) {
            return;
        }
        std::string prefix = topic_prefix_;
        while (!prefix.empty() && prefix.back() == '/') {
            prefix.pop_back();
        }
        const std::string topic =
            prefix + "/layer_" + std::to_string(static_cast<unsigned>(layer)) + "/state";

        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).durability_volatile();
        if (qos_reliable_) {
            qos.reliable();
        } else {
            qos.best_effort();
        }
        pub_ = this->create_publisher<shuttle_msgs::msg::ShuttleState>(topic, qos);
        bound_layer_ = layer;
        RCLCPP_INFO(this->get_logger(), "mock 车辆 %u 发布到 %s", board_id_, topic.c_str());
    }

    // 按固定步进间隔向终点移动一格（先沿 X 再沿 Y），到达终点后自动掉头往返
    void advance_position() {
        const auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_step_time_).count();
        if (elapsed < step_interval_sec_) {
            return;
        }
        last_step_time_ = now;

        if (cur_x_ == end_x_ && cur_y_ == end_y_) {
            // 到达终点后自动折返，便于持续观察双向移动
            std::swap(start_x_, end_x_);
            std::swap(start_y_, end_y_);
        }

        if (cur_x_ < end_x_) {
            cur_x_++;
            move_dir_ = 2;
        } else if (cur_x_ > end_x_) {
            cur_x_--;
            move_dir_ = 1;
        } else if (cur_y_ < end_y_) {
            cur_y_++;
            move_dir_ = 4;
        } else if (cur_y_ > end_y_) {
            cur_y_--;
            move_dir_ = 3;
        } else {
            move_dir_ = 0;
        }
    }

    void on_timer() {
        // 1. 定时读取参数，支持运行中通过 ros2 param set 动态切层或改任务来源
        uint8_t param_layer = static_cast<uint8_t>(this->get_parameter("layer").as_int());
        task_source_ = static_cast<uint8_t>(this->get_parameter("task_source").as_int());
        battery_pct_ = static_cast<uint8_t>(this->get_parameter("battery_pct").as_int());

        if (param_layer > 0 && param_layer != layer_) {
            layer_ = param_layer;
            if (!feed_local_udp_) {
                bind_layer_publisher(layer_);
            }
        }

        // 2. 推进模拟坐标，构造与行走顺序（先 X 后 Y）一致的折线关键点并发送 UDP v2 或 ROS 2 消息
        advance_position();

        const bool has_traj = (start_x_ != end_x_ || start_y_ != end_y_);
        const uint8_t car_state = is_charging_
                                    ? SHUTTLE_CAR_STATE_CHARGING
                                    : (has_traj ? SHUTTLE_CAR_STATE_BUSY : SHUTTLE_CAR_STATE_READY);

        std::vector<std::array<uint8_t, 3>> waypoints;
        if (has_traj) {
            waypoints.push_back({start_x_, start_y_, layer_});
            if (start_x_ != end_x_ && start_y_ != end_y_) {
                // advance_position() 先沿 X 走到 end_x_，再沿 Y 走到 end_y_
                waypoints.push_back({end_x_, start_y_, layer_});
            }
            waypoints.push_back({end_x_, end_y_, layer_});
        }

        if (feed_local_udp_) {
            if (udp_fd_ < 0) {
                return;
            }
            ShuttleLocalStatePacket pkt;
            std::memset(&pkt, 0, sizeof(pkt));
            pkt.magic = SHUTTLE_LOCAL_STATE_MAGIC;
            pkt.version = SHUTTLE_LOCAL_STATE_VERSION;
            pkt.board_id = board_id_;
            pkt.cur_x = cur_x_;
            pkt.cur_y = cur_y_;
            pkt.cur_z = layer_;
            pkt.has_trajectory = has_traj ? 1u : 0u;
            pkt.start_x = start_x_;
            pkt.start_y = start_y_;
            pkt.start_z = layer_;
            pkt.end_x = end_x_;
            pkt.end_y = end_y_;
            pkt.end_z = layer_;
            pkt.task_source = has_traj ? task_source_ : SHUTTLE_TASK_SOURCE_NONE;
            pkt.car_state = car_state;
            pkt.move_dir = move_dir_;
            pkt.run_mode = 1u;
            pkt.is_moving = has_traj ? 1u : 0u;
            pkt.has_rack = has_rack_ ? 1u : 0u;
            pkt.has_error = 0u;
            pkt.battery_pct = battery_pct_;
            pkt.is_charging = is_charging_ ? 1u : 0u;
            pkt.waypoint_count = static_cast<uint8_t>(waypoints.size());
            for (size_t i = 0; i < waypoints.size() && i < SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS; ++i) {
                pkt.waypoints[i].x = waypoints[i][0];
                pkt.waypoints[i].y = waypoints[i][1];
                pkt.waypoints[i].z = waypoints[i][2];
            }
            pkt.timestamp_ms = static_cast<uint64_t>(now_utc_ms());

            (void)sendto(udp_fd_, &pkt, sizeof(pkt), 0,
                         reinterpret_cast<const struct sockaddr *>(&udp_dst_), sizeof(udp_dst_));
            return;
        }

        if (!pub_) {
            return;
        }

        shuttle_msgs::msg::ShuttleState msg;
        msg.stamp = this->now();
        msg.board_id = board_id_;
        msg.cur_x = cur_x_;
        msg.cur_y = cur_y_;
        msg.cur_z = layer_;
        msg.has_trajectory = has_traj;
        msg.start_x = start_x_;
        msg.start_y = start_y_;
        msg.start_z = layer_;
        msg.end_x = end_x_;
        msg.end_y = end_y_;
        msg.end_z = layer_;
        for (const auto & pt : waypoints) {
            msg.path_x.push_back(pt[0]);
            msg.path_y.push_back(pt[1]);
            msg.path_z.push_back(pt[2]);
        }
        msg.task_source = has_traj ? task_source_ : shuttle_msgs::msg::ShuttleState::TASK_SOURCE_NONE;
        msg.car_state = car_state;
        msg.move_dir = move_dir_;
        msg.run_mode = 1;
        msg.is_moving = has_traj;
        msg.has_rack = has_rack_;
        msg.has_error = false;
        msg.battery_pct = battery_pct_;
        msg.is_charging = is_charging_;
        pub_->publish(msg);
    }

    uint16_t board_id_{101};
    uint8_t layer_{1};
    uint8_t bound_layer_{0};
    uint8_t start_x_{1};
    uint8_t start_y_{1};
    uint8_t end_x_{1};
    uint8_t end_y_{8};
    uint8_t cur_x_{1};
    uint8_t cur_y_{1};
    uint8_t move_dir_{0};
    uint8_t task_source_{1};
    uint8_t battery_pct_{85};
    bool has_rack_{false};
    bool is_charging_{false};
    double step_interval_sec_{1.5};
    double publish_rate_hz_{5.0};
    std::string topic_prefix_;
    bool qos_reliable_{false};
    bool feed_local_udp_{false};
    std::string udp_host_;
    int udp_port_{SHUTTLE_LOCAL_STATE_UDP_PORT};

    int udp_fd_{-1};
    struct sockaddr_in udp_dst_{};
    std::chrono::steady_clock::time_point last_step_time_{};

    rclcpp::Publisher<shuttle_msgs::msg::ShuttleState>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MockShuttleNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
