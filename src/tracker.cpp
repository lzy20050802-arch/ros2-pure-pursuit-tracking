#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "drive_lab/pursuit.hpp"

using namespace drive;
using Odom = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::Twist;
using Route = nav_msgs::msg::Path;
using Target = geometry_msgs::msg::PointStamped;

class Tracker final : public rclcpp::Node {
  std::unique_ptr<Controller> control;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
  rclcpp::Publisher<Twist>::SharedPtr commands;
  rclcpp::Publisher<Route>::SharedPtr reference_pub, actual_pub;
  rclcpp::Publisher<Target>::SharedPtr target_pub;
  rclcpp::Subscription<Odom>::SharedPtr subscription;
  Route actual;
  Twist last_command;
  int64_t stamp = -1;
  bool stopped = false;
  std::chrono::steady_clock::time_point last_rx;
  rclcpp::TimerBase::SharedPtr watchdog;

  void update(const Odom& msg) {
    auto ns = rclcpp::Time(msg.header.stamp).nanoseconds();
    last_rx = std::chrono::steady_clock::now();
    if (ns < stamp) return;
    if (ns == stamp) {
      commands->publish(last_command);
      return;
    }
    stamp = ns;
    const auto& pose = msg.pose.pose;
    const auto& q = pose.orientation;
    const tf2::Quaternion rot(q.x, q.y, q.z, q.w);
    if (std::abs(rot.length2() - 1) > .001 ||
        !std::isfinite(rot.length2() + pose.position.x + pose.position.y)) {
      last_command = Twist{};
      commands->publish(last_command);
      return;
    }
    const tf2::Transform transform(rot, {pose.position.x, pose.position.y, 0});
    double yaw, pitch, roll;
    transform.getBasis().getRPY(roll, pitch, yaw);
    const Pose state{{pose.position.x, pose.position.y}, yaw};
    const auto row = control->update(state);
    const auto local =
        transform.inverse() * tf2::Vector3(row.goal.x, row.goal.y, 0);
    const auto expected = rotate(row.goal - state.p, -yaw);
    if (std::hypot(local.x() - expected.x, local.y() - expected.y) > 1e-6)
      throw std::runtime_error("tf2 target transform mismatch");
    geometry_msgs::msg::TransformStamped frame;
    frame.header.stamp = msg.header.stamp;
    frame.header.frame_id = "odom";
    frame.child_frame_id = "base_link";
    frame.transform.translation.x = state.p.x;
    frame.transform.translation.y = state.p.y;
    frame.transform.rotation = q;
    tf->sendTransform(frame);
    Target marker;
    marker.header = frame.header;
    marker.point.x = row.goal.x;
    marker.point.y = row.goal.y;
    target_pub->publish(marker);
    geometry_msgs::msg::PoseStamped p;
    p.header = frame.header;
    p.pose = pose;
    actual.header = frame.header;
    actual.poses.push_back(p);
    if (actual.poses.size() % 10 == 1 || (row.arrived && !stopped))
      actual_pub->publish(actual);
    if (row.arrived && !stopped)
      RCLCPP_INFO(get_logger(), "Reached target after %zu feedback samples",
                  actual.poses.size());
    stopped = row.arrived;
    last_command.linear.x = row.cmd.v;
    last_command.angular.z = row.cmd.w;
    commands->publish(last_command);
  }

 public:
  Tracker() : Node("path_tracker") {
    Settings cfg;
    cfg.shape = declare_parameter<std::string>("shape", cfg.shape);
    cfg.method = declare_parameter<std::string>("method", cfg.method);
    cfg.profile = declare_parameter<std::string>("profile", cfg.profile);
    cfg.offset = declare_parameter("offset", cfg.offset);
    cfg.speed = declare_parameter("speed", cfg.speed);
    cfg.lookahead = declare_parameter("lookahead", cfg.lookahead);
    control = std::make_unique<Controller>(cfg);
    commands = create_publisher<Twist>("/cmd_vel", 10);
    target_pub = create_publisher<Target>("/lookahead_point", 10);
    const auto qos = rclcpp::QoS(1).transient_local();
    reference_pub = create_publisher<Route>("/reference_path", qos);
    actual_pub = create_publisher<Route>("/actual_path", qos);
    tf = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    Route route;
    route.header.frame_id = "odom";
    for (auto pt : control->path) {
      geometry_msgs::msg::PoseStamped p;
      p.header = route.header;
      p.pose.position.x = pt.p.x;
      p.pose.position.y = pt.p.y;
      p.pose.orientation.w = 1;
      route.poses.push_back(p);
    }
    reference_pub->publish(route);
    subscription = create_subscription<Odom>(
        "/odom", 10, [this](Odom::ConstSharedPtr msg) { update(*msg); });
    watchdog = create_wall_timer(std::chrono::milliseconds(250), [this] {
      if (stamp >= 0 && !stopped &&
          std::chrono::steady_clock::now() - last_rx >
              std::chrono::seconds(2)) {
        last_command = Twist{};
        commands->publish(last_command);
      }
    });
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Tracker>());
  rclcpp::shutdown();
}
