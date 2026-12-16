// safety_stop: passes teleop commands through, but blocks forward motion
// when the lidar sees something too close in front of the robot.
//
// Subscribes: /scan (sensor_msgs/LaserScan), /cmd_vel_teleop (geometry_msgs/Twist)
// Publishes:  /cmd_vel (geometry_msgs/Twist)

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class SafetyStop : public rclcpp::Node
{
public:
  SafetyStop(): Node("safety_stop")
  {
    // Tunable without recompiling: ros2 run ... --ros-args -p stop_distance:=0.5
    stop_distance_ = this->declare_parameter("stop_distance", 0.4);  // metres
    cone_deg_ = this->declare_parameter("cone_deg", 30.0);           // degrees each side of straight ahead

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { scan_callback(msg); });

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_teleop", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) { cmd_callback(msg); });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "safety_stop ready: stop_distance=%.2f m, cone=+/-%.0f deg",
      stop_distance_, cone_deg_);
  }

private:
  // Every new lidar sweep: find the closest valid reading in the front cone and store it.
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const double cone = cone_deg_ * M_PI / 180.0;  // degrees -> radians

    // ray index = (angle - angle_min) / angle_increment
    int start = static_cast<int>((-cone - msg->angle_min) / msg->angle_increment);
    int end = static_cast<int>((cone - msg->angle_min) / msg->angle_increment);

    // never read outside the list
    start = std::max(start, 0);
    end = std::min(end, static_cast<int>(msg->ranges.size()) - 1);

    float closest = std::numeric_limits<float>::infinity();
    for (int i = start; i <= end; ++i) {
      const float r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r < closest) {
        closest = r;
      }
    }
    closest_front_ = closest;

    // Teleop only publishes on key presses, and the wheel controller holds the
    // last speed it got. So check here too: if the last command is driving
    // forward into something, send a stop now instead of waiting for a key.
    if (closest_front_ < stop_distance_ && last_cmd_.linear.x > 0.0) {
      geometry_msgs::msg::Twist out = last_cmd_;
      out.linear.x = 0.0;  // keep any turning
      cmd_pub_->publish(out);
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Obstacle %.2f m ahead - forward motion blocked", closest_front_);
    }
  }

  // Every teleop command: block forward motion if something is too close, then pass it on.
  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_ = *msg;                      // remember it for scan_callback
    geometry_msgs::msg::Twist out = *msg;  // copy the incoming command

    if (closest_front_ < stop_distance_ && out.linear.x > 0.0) {
      out.linear.x = 0.0;  // no forward; turning and reversing still allowed
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Obstacle %.2f m ahead - forward motion blocked", closest_front_);
    }

    cmd_pub_->publish(out);
  }

  double stop_distance_;
  double cone_deg_;
  float closest_front_ = std::numeric_limits<float>::infinity();
  geometry_msgs::msg::Twist last_cmd_;  // last teleop command (starts all zeros)

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyStop>());
  rclcpp::shutdown();
  return 0;
}