#pragma once
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "keyboard_interfaces/srv/key_pose.hpp"
#include <Eigen/Geometry>
#include <tf2_eigen/tf2_eigen.hpp>
#include <geometry_msgs/msg/pose_array.hpp> // Used for the storing poses 
#include <iomanip> 
using std::placeholders::_1;
static const std::string PLANNING_GROUP = "arm";

class PoseSubscriberMover : public rclcpp::Node
{
public:
  PoseSubscriberMover();
  void init_moveit();

private:
  
  void string_callback(const std_msgs::msg::String::SharedPtr msg);
  geometry_msgs::msg::PoseStamped get_key_pose(const std::string & key);
  bool plan_and_execute(const geometry_msgs::msg::PoseStamped & pose_msg);
  bool move_to_xyz(double x, double y, double z);
  geometry_msgs::msg::PoseStamped camera_pose_to_base(const geometry_msgs::msg::Pose & pose_in_cam);
  void back_off(auto pose);

  std::string target_keys_;  // testing
  char current_key_ = '?'; //testing 
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr string_sub_;
  rclcpp::Client<keyboard_interfaces::srv::KeyPose>::SharedPtr key_pose_client_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_pos_; // just bottom 3 joints
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> wrist_; // just wrist roll and pitch
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> moveit_executor_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_poses_pub_; // Thing 1 
  geometry_msgs::msg::PoseArray target_poses_; // Thing 2 -> both for storing + printing poses. 
  std::thread moveit_spin_thread_;
  std::thread typing_thread_;
  std::atomic<bool> is_typing_{false};

  geometry_msgs::msg::PoseStamped home_pose_;
};