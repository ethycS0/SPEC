#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

// --- IMPORT YOUR C LIBRARIES ---
extern "C" {
#include "linux_link.h"          // (Optional) if you use linux specific helpers
#include "serial_interface.h"    // Defines serial functions
#include "session_messages.pb.h" // Defines SPEC_MSG, IMU, etc.
#include "spec.h"                // Defines register_subscription
#include "spec_link.h"           // Defines spec_master_setup, spec_process
}

using namespace std::chrono_literals;

class ImuBridgeNode : public rclcpp::Node {
      public:
        ImuBridgeNode() : Node("imu_bridge_node") {
                publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);

                // Timer to pump your serial process loop (e.g., 1000Hz or faster)
                // This replaces the "while(1)" in your main.c
                timer_ = this->create_wall_timer(1ms, std::bind(&ImuBridgeNode::process_serial, this));

                // Initialize your library
                // Note: Hardcoding port for now, simpler to test
                const char *port = "/dev/ttyUSB1";
                RCLCPP_INFO(this->get_logger(), "Initializing Serial on %s", port);
                spec_master_setup(port, 921600, 500);

                // Register the C callback
                // We pass 'this' as the context so we can publish from the static C function
                register_subscription(SPEC_MSG_Type__IMU, c_trampoline, this);
        }

      private:
        // This is the static C-compatible function your library calls
        static void c_trampoline(const SPEC_MSG *msg, void *ctx) {
                // Cast context back to C++ object and call member function
                ImuBridgeNode *node = static_cast<ImuBridgeNode *>(ctx);
                node->imu_callback(msg);
        }

        void imu_callback(const SPEC_MSG *msg) {
                if (msg->which_payload != SPEC_MSG_imu_tag)
                        return;

                auto message = sensor_msgs::msg::Imu();

                // 1. Header
                message.header.stamp = this->get_clock()->now();
                message.header.frame_id = "imu_link";

                // 2. Orientation
                // Proto: Quaternion orientation
                message.orientation.w = msg->payload.imu.orientation.w;
                message.orientation.x = msg->payload.imu.orientation.x;
                message.orientation.y = msg->payload.imu.orientation.y;
                message.orientation.z = msg->payload.imu.orientation.z;

                // 3. Angular Velocity (Gyro)
                // Proto: Vec3 angular_velocity
                // ERROR WAS HERE: changed .gyro -> .angular_velocity
                message.angular_velocity.x = msg->payload.imu.angular_velocity.x;
                message.angular_velocity.y = msg->payload.imu.angular_velocity.y;
                message.angular_velocity.z = msg->payload.imu.angular_velocity.z;

                // 4. Linear Acceleration (Accel)
                // Proto: Vec3 linear_acceleration
                // ERROR LIKELY HERE TOO: changed .accel -> .linear_acceleration
                message.linear_acceleration.x = msg->payload.imu.linear_acceleration.x;
                message.linear_acceleration.y = msg->payload.imu.linear_acceleration.y;
                message.linear_acceleration.z = msg->payload.imu.linear_acceleration.z;

                publisher_->publish(message);
        }

        void process_serial() {
                // Call your library's process function
                spec_process(100);
        }

        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<ImuBridgeNode>());
        rclcpp::shutdown();
        return 0;
}
