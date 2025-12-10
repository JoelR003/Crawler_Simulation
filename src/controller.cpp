#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <termios.h>
#include <unistd.h>
#include <thread>
#include <iostream>
#include <cmath>

class KeyboardTeleop : public rclcpp::Node {
public:
    KeyboardTeleop() : Node("controller"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        std::thread(&KeyboardTeleop::keyboardLoop, this).detach();

        std::cout << R"(
Arrow keys to move in GLOBAL coordinates:
 ↑ : forward
 ↓ : backward
 ← : rotate left
 → : rotate right

Speed control:
 w : increase linear speed
 x : decrease linear speed
 e : increase angular speed
 c : decrease angular speed

 q : quit
)" << std::endl;
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    double speed_ = 0.5;
    double turn_ = 1.0;

    double getYawFromTF() {
        try {
            auto tf = tf_buffer_.lookupTransform("odom", "base_link", tf2::TimePointZero);
            auto q = tf.transform.rotation;
            tf2::Quaternion quat(q.x, q.y, q.z, q.w);
            double roll, pitch, yaw;
            tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
            return yaw;
        } catch (const tf2::TransformException &e) {
            RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", e.what());
            return 0.0;
        }
    }

    void keyboardLoop() {
        struct termios oldt, newt;
        tcgetattr(STDIN_FILENO, &oldt);
        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);

        char c;
        while (rclcpp::ok()) {
            geometry_msgs::msg::Twist msg;

            if (read(STDIN_FILENO, &c, 1) < 0) continue;

            if (c == '\x1b') { // Arrow key
                char seq[2];
                if (read(STDIN_FILENO, &seq[0], 1) < 0) continue;
                if (read(STDIN_FILENO, &seq[1], 1) < 0) continue;

                if (seq[0] == '[') {
                    double vx = 0.0, vy = 0.0;
                    switch (seq[1]) {
                        case 'A': vx = speed_; break;      // up
                        case 'B': vx = -speed_; break;     // down
                        case 'C': msg.angular.z = -turn_; break; // right
                        case 'D': msg.angular.z = turn_; break;  // left
                    }

                    if (vx != 0.0 || vy != 0.0) {
                        double yaw = getYawFromTF();
                        msg.linear.x = std::cos(yaw) * vx - std::sin(yaw) * vy;
                        msg.linear.y = std::sin(yaw) * vx + std::cos(yaw) * vy;
                    }
                }
            } else {
                switch (c) {
                    case 'w': speed_ *= 1.1; std::cout << "Linear speed: " << speed_ << std::endl; break;
                    case 'x': speed_ *= 0.9; std::cout << "Linear speed: " << speed_ << std::endl; break;
                    case 'e': turn_ *= 1.1; std::cout << "Angular speed: " << turn_ << std::endl; break;
                    case 'c': turn_ *= 0.9; std::cout << "Angular speed: " << turn_ << std::endl; break;
                    case 'q':
                        std::cout << "Quitting...\n";
                        rclcpp::shutdown();
                        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
                        return;
                }
            }

            publisher_->publish(msg);
        }

        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KeyboardTeleop>());
    rclcpp::shutdown();
    return 0;
}
