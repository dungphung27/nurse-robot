#include <cmath>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <rclcpp/rclcpp.hpp>

namespace gazebo {
class NurseFlatBase : public ModelPlugin {
  using Steady = std::chrono::steady_clock;
  physics::ModelPtr model_;
  physics::LinkPtr base_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  geometry_msgs::msg::Twist cmd_;
  Steady::time_point last_cmd_{};
  common::Time last_pub_;
  common::Time last_update_;
  bool heading_initialized_ = false;
  bool odom_initialized_ = false;
  double yaw_ref_ = 0.0;
  double last_wz_ = 0.0;
  double last_pub_yaw_ = 0.0;
  static double Wrap(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    base_ = model_->GetLink("base_link");
    if (!base_) { gzerr << "NurseFlatBase: base_link not found\n"; return; }
    node_ = gazebo_ros::Node::Get(sdf);
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_gazebo", rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
            !std::isfinite(msg->angular.z)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        cmd_ = *msg;
        last_cmd_ = Steady::now();
      });
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    last_pub_ = model_->GetWorld()->SimTime();
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&NurseFlatBase::OnUpdate, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "NurseFlatBase v2: planar heading reference + base-only velocity");
  }

  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_ = geometry_msgs::msg::Twist{};
    last_cmd_ = Steady::time_point{};
    heading_initialized_ = false;
    odom_initialized_ = false;
    last_wz_ = 0.0;
    if (model_) last_pub_ = model_->GetWorld()->SimTime();
  }

  void OnUpdate(const common::UpdateInfo &info) {
    if (!base_) return;
    geometry_msgs::msg::Twist cmd;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::chrono::duration<double>(Steady::now() - last_cmd_).count() < 0.35)
        cmd = cmd_;
    }
    // Integrate only the commanded yaw rate, using simulation time.
    // The previous command was active during the preceding physics step.
    auto desired = base_->WorldPose();
    if (!heading_initialized_ || info.simTime < last_update_) {
      yaw_ref_ = desired.Rot().Yaw();
      heading_initialized_ = true;
      odom_initialized_ = false;
      last_pub_ = info.simTime;
    } else {
      const double dt = (info.simTime - last_update_).Double();
      yaw_ref_ = Wrap(yaw_ref_ + last_wz_ * dt);
    }
    last_update_ = info.simTime;
    last_wz_ = cmd.angular.z;
    // Project the base attitude while keeping its XYZ position and the
    // relative configuration of the articulated model. Ideal planar mode.
    if (std::abs(desired.Rot().Roll()) > 1e-5 ||
        std::abs(desired.Rot().Pitch()) > 1e-5 ||
        std::abs(Wrap(desired.Rot().Yaw() - yaw_ref_)) > 1e-5) {
      desired.Rot() = ignition::math::Quaterniond(0, 0, yaw_ref_);
      model_->SetLinkWorldPose(desired, "base_link");
    }
    const auto pose = base_->WorldPose();
    const double yaw = yaw_ref_;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto previous_velocity = base_->WorldLinearVel();
    // Preserve Z velocity: gravity and floor contacts remain active.
    // Never assign a common velocity to the arm or other articulated links.
    base_->SetLinearVel(ignition::math::Vector3d(
      c*cmd.linear.x - s*cmd.linear.y,
      s*cmd.linear.x + c*cmd.linear.y,
      previous_velocity.Z()));
    base_->SetAngularVel(ignition::math::Vector3d(0, 0, cmd.angular.z));

    if (!odom_initialized_ || info.simTime < last_pub_) {
      last_pub_ = info.simTime;
      last_pub_yaw_ = pose.Rot().Yaw();
      odom_initialized_ = true;
      return;
    }
    const double pub_dt = (info.simTime - last_pub_).Double();
    if (pub_dt < 1.0/30.0) return;
    // Yaw rate from successive corrected poses, not solver impulses.
    const double measured_wz = Wrap(pose.Rot().Yaw() - last_pub_yaw_) / pub_dt;
    last_pub_yaw_ = pose.Rot().Yaw();
    last_pub_ = info.simTime;
    const auto velocity = previous_velocity;
    nav_msgs::msg::Odometry od;
    od.header.stamp.sec = static_cast<int32_t>(info.simTime.sec);
    od.header.stamp.nanosec = static_cast<uint32_t>(info.simTime.nsec);
    od.header.frame_id = "odom";
    od.child_frame_id = "base_link";
    od.pose.pose.position.x = pose.Pos().X();
    od.pose.pose.position.y = pose.Pos().Y();
    od.pose.pose.position.z = pose.Pos().Z();
    od.pose.pose.orientation.x = pose.Rot().X();
    od.pose.pose.orientation.y = pose.Rot().Y();
    od.pose.pose.orientation.z = pose.Rot().Z();
    od.pose.pose.orientation.w = pose.Rot().W();
    od.twist.twist.linear.x = c*velocity.X() + s*velocity.Y();
    od.twist.twist.linear.y = -s*velocity.X() + c*velocity.Y();
    od.twist.twist.angular.z = measured_wz;
    for (auto *cov : {&od.pose.covariance, &od.twist.covariance}) {
      (*cov)[0] = (*cov)[7] = 0.0001;
      (*cov)[14] = (*cov)[21] = (*cov)[28] = 1e6;
      (*cov)[35] = 0.01;
    }
    odom_->publish(od);
    geometry_msgs::msg::TransformStamped tr;
    tr.header = od.header;
    tr.child_frame_id = od.child_frame_id;
    tr.transform.translation.x = od.pose.pose.position.x;
    tr.transform.translation.y = od.pose.pose.position.y;
    tr.transform.translation.z = od.pose.pose.position.z;
    tr.transform.rotation = od.pose.pose.orientation;
    tf_->sendTransform(tr);
  }
};
GZ_REGISTER_MODEL_PLUGIN(NurseFlatBase)
}  // namespace gazebo
