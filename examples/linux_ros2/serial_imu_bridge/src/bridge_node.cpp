#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

extern "C" {
#include "linux_link.h"
#include "serial_interface.h"
#include "session_messages.pb.h"
#include "spec.h"
#include "spec_link.h"
}

using namespace std::chrono_literals;

class BridgeBase {
      public:
        virtual ~BridgeBase() = default;
};

// --- Serial (SPEC) -> ROS Bridge ---
template <typename T> class SpecToRosBridge : public BridgeBase {
      public:
        using ConverterFunc = std::function<void(const SPEC_MSG *, T &)>;

        SpecToRosBridge(rclcpp::Node *node, SPEC_MSG_Type spec_type, const std::string &ros_topic, ConverterFunc converter)
            : converter_(converter) {

                publisher_ = node->create_publisher<T>(ros_topic, 10);

                // Register C Callback with 'this' context
                bool success = register_subscription(spec_type, c_trampoline, this);
                if (success) {
                        RCLCPP_INFO(node->get_logger(), "RX Bridge: SPEC[%d] -> ROS[%s]", spec_type, ros_topic.c_str());
                } else {
                        RCLCPP_ERROR(node->get_logger(), "Failed to register RX Bridge for type %d", spec_type);
                }
        }

      private:
        typename rclcpp::Publisher<T>::SharedPtr publisher_;
        ConverterFunc converter_;

        static void c_trampoline(const SPEC_MSG *msg, void *ctx) {
                auto *self = static_cast<SpecToRosBridge<T> *>(ctx);
                self->handle_spec_message(msg);
        }

        void handle_spec_message(const SPEC_MSG *msg) {
                T ros_msg;
                converter_(msg, ros_msg);
                publisher_->publish(ros_msg);
        }
};

// --- ROS -> Serial (SPEC) Bridge ---
template <typename T> class RosToSpecBridge : public BridgeBase {
      public:
        using ConverterFunc = std::function<void(const T &, SPEC_MSG &)>;

        RosToSpecBridge(rclcpp::Node *node, const std::string &ros_topic, SPEC_MSG_Type spec_type_tag, ConverterFunc converter)
            : converter_(converter) {

                subscription_ = node->create_subscription<T>(
                    ros_topic, 10, std::bind(&RosToSpecBridge::ros_callback, this, std::placeholders::_1));

                RCLCPP_INFO(node->get_logger(), "TX Bridge: ROS[%s] -> SPEC[%d]", ros_topic.c_str(), spec_type_tag);
        }

      private:
        typename rclcpp::Subscription<T>::SharedPtr subscription_;
        ConverterFunc converter_;

        void ros_callback(const typename T::SharedPtr msg) {
                SPEC_MSG spec_msg;
                memset(&spec_msg, 0, sizeof(SPEC_MSG));

                converter_(*msg, spec_msg);

                if (!spec_publish(&spec_msg)) {
                        // Optional: error logging
                }
        }
};

class SerialBridgeNode : public rclcpp::Node {
      public:
        SerialBridgeNode(const std::string &port, int baud) : Node("serial_bridge_node") {

                RCLCPP_INFO(this->get_logger(), "Opening Serial Port %s at %d", port.c_str(), baud);
                spec_master_setup(port.c_str(), baud, 500);

                timer_ = this->create_wall_timer(1ms, std::bind(&SerialBridgeNode::process_loop, this));
        }

        // Helper: Create RX Bridge
        template <typename RosMsgT>
        void bridge_spec_to_ros(SPEC_MSG_Type spec_type, std::string ros_topic,
                                typename SpecToRosBridge<RosMsgT>::ConverterFunc converter) {
                bridges_.push_back(std::make_shared<SpecToRosBridge<RosMsgT>>(this, spec_type, ros_topic, converter));
        }

        // Helper: Create TX Bridge
        template <typename RosMsgT>
        void bridge_ros_to_spec(SPEC_MSG_Type spec_type_tag, std::string ros_topic,
                                typename RosToSpecBridge<RosMsgT>::ConverterFunc converter) {
                bridges_.push_back(std::make_shared<RosToSpecBridge<RosMsgT>>(this, ros_topic, spec_type_tag, converter));
        }

      private:
        void process_loop() { spec_process(100); }

        rclcpp::TimerBase::SharedPtr timer_;
        std::vector<std::shared_ptr<BridgeBase>> bridges_;
};

int main(int argc, char *argv[]) {
        rclcpp::init(argc, argv);

        const char *port = "/dev/ttyUSB1";
        if (argc > 1) {
                port = argv[1];
        }

        auto node = std::make_shared<SerialBridgeNode>(port, 921600);

        // IMU Callback lambda
        auto imu_converter = [](const SPEC_MSG *src, sensor_msgs::msg::Imu &dest) {
                if (src->which_payload != SPEC_MSG_imu_tag)
                        return;

                dest.header.frame_id = "imu_link";
                dest.header.stamp = rclcpp::Clock().now();

                dest.orientation.w = src->payload.imu.orientation.w;
                dest.orientation.x = src->payload.imu.orientation.x;
                dest.orientation.y = src->payload.imu.orientation.y;
                dest.orientation.z = src->payload.imu.orientation.z;

                dest.angular_velocity.x = src->payload.imu.angular_velocity.x;
                dest.angular_velocity.y = src->payload.imu.angular_velocity.y;
                dest.angular_velocity.z = src->payload.imu.angular_velocity.z;

                dest.linear_acceleration.x = src->payload.imu.linear_acceleration.x;
                dest.linear_acceleration.y = src->payload.imu.linear_acceleration.y;
                dest.linear_acceleration.z = src->payload.imu.linear_acceleration.z;
        };
        node->bridge_spec_to_ros<sensor_msgs::msg::Imu>(SPEC_MSG_Type__IMU, "imu/data", imu_converter);

        // CMD_VEL Callback Lambda
        auto cmd_vel_converter = [](const geometry_msgs::msg::Twist &src, SPEC_MSG &dest) {
                dest.type = SPEC_MSG_Type__CMD_VEL;
                dest.which_payload = SPEC_MSG_cmd_vel_tag;

                dest.payload.cmd_vel.linear = (int32_t)(src.linear.x * 100.0);
                dest.payload.cmd_vel.angular = (int32_t)(src.angular.z * 100.0);
                dest.payload.cmd_vel.side = (int32_t)(src.linear.y * 100.0);
        };
        node->bridge_ros_to_spec<geometry_msgs::msg::Twist>(SPEC_MSG_Type__CMD_VEL, "cmd_vel", cmd_vel_converter);

        // 4. Run
        RCLCPP_INFO(node->get_logger(), "Bridge Node Running. Waiting for data...");
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
}
