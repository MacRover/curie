#include "moveit_testing.hpp"
#include <sstream>
#include <moveit_msgs/msg/constraints.hpp>

// REMEMBER VCAN
/*
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
ip link show vcan0

Copy paste below to create the rviz box 
ros2 topic pub /visualization_marker visualization_msgs/msg/Marker "{header: {frame_id: 'world'}, ns: 'my_rectangle', id: 0, type: 4, action: 0, pose: {orientation: {w: 1.0}}, scale: {x: 0.01}, color: {r: 0.0, g: 1.0, b: 0.0, a: 1.0}, points: [{x: 0.922, y: 0.216, z: 0.81589}, {x: 0.922, y: -0.138, z: 0.81589}, {x: 0.922, y: -0.138, z: 0.69289}, {x: 0.922, y: 0.216, z: 0.69289}, {x: 0.922, y: 0.216, z: 0.81589}]}"
*/

PoseSubscriberMover::PoseSubscriberMover() : Node(
    "moveit_testing",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
{
    string_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/target_string", 10,
        std::bind(&PoseSubscriberMover::string_callback, this, _1));
    key_pose_client_ = this->create_client<keyboard_interfaces::srv::KeyPose>("key_pose");
    target_poses_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/target_poses", 10);

    RCLCPP_INFO(this->get_logger(), "[DEBUG] PoseSubscriberMover constructed. Subscribed to /target_string, created key_pose client.");
}

void PoseSubscriberMover::init_moveit()
{
    RCLCPP_INFO(this->get_logger(), "[DEBUG] init_moveit() starting");

    auto moveit_node = std::make_shared<rclcpp::Node>("moveit_internal");
    // Order must match the planning group's joint order
    static const std::vector<double> kHomeJoints = {0.0,  -0.593412, 1.3439, 0.733038, 0.0};
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        moveit_node, PLANNING_GROUP);
    arm_pos_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node, "arm_pos");
    wrist_   = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node, "wrist");
    moveit_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    moveit_executor_->add_node(moveit_node);
    moveit_spin_thread_ = std::thread([this]() {
        RCLCPP_INFO(this->get_logger(), "[DEBUG] moveit_internal executor spin thread started");
        moveit_executor_->spin();
        RCLCPP_INFO(this->get_logger(), "[DEBUG] moveit_internal executor spin thread exiting");
    });

    RCLCPP_INFO(this->get_logger(), "[DEBUG] Calling move_group_->getCurrentPose() to establish home_pose_");
    const auto model = move_group_->getRobotModel();
    moveit::core::RobotState st(model);
    st.setToDefaultValues();
    st.setJointGroupPositions(PLANNING_GROUP, kHomeJoints);
    st.update();
    home_pose_.header.frame_id = model->getModelFrame();
    home_pose_.pose = tf2::toMsg(st.getGlobalLinkTransform("endeffector_link"));

    RCLCPP_INFO(this->get_logger(), "Current pose: x=%.3f y=%.3f z=%.3f",
        home_pose_.pose.position.x,
        home_pose_.pose.position.y,
        home_pose_.pose.position.z);

    // DEBUG: also report orientation of the captured home pose, since
    // plan_and_execute() inherits this orientation implicitly via home_pose_
    RCLCPP_INFO(this->get_logger(),
        "[DEBUG] home_pose_ orientation: x=%.3f y=%.3f z=%.3f w=%.3f, frame_id=%s",
        home_pose_.pose.orientation.x,
        home_pose_.pose.orientation.y,
        home_pose_.pose.orientation.z,
        home_pose_.pose.orientation.w,
        home_pose_.header.frame_id.c_str());

    move_group_->setStartStateToCurrentState();
    move_group_->setJointValueTarget(kHomeJoints);
    moveit::planning_interface::MoveGroupInterface::Plan home_plan;
    if (move_group_->plan(home_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        move_group_->execute(home_plan);
        RCLCPP_INFO(this->get_logger(), "[DEBUG] Moved to kHomeJoints");
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to plan to kHomeJoints");
    }
    RCLCPP_INFO(this->get_logger(), "[DEBUG] init_moveit() complete");
}

geometry_msgs::msg::PoseStamped PoseSubscriberMover::get_key_pose(const std::string & key)
{
    RCLCPP_INFO(this->get_logger(), "[DEBUG] get_key_pose('%s') called, waiting for service...", key.c_str());

    if (!key_pose_client_->wait_for_service(std::chrono::seconds(2))) {
        RCLCPP_ERROR(this->get_logger(), "KeyPose service not available");
        return geometry_msgs::msg::PoseStamped();
    }

    RCLCPP_INFO(this->get_logger(), "[DEBUG] key_pose service is available, sending request for '%s'", key.c_str());

    auto request = std::make_shared<keyboard_interfaces::srv::KeyPose::Request>();
    request->key = key;

    auto future = key_pose_client_->async_send_request(request);

    RCLCPP_INFO(this->get_logger(), "[DEBUG] Request sent for '%s', now blocking on future.wait()", key.c_str());
    future.wait();
    RCLCPP_INFO(this->get_logger(), "[DEBUG] future.wait() returned for '%s'", key.c_str());

    auto response = future.get();
    if (!response->success) {
        RCLCPP_WARN(this->get_logger(), "Invalid key requested: '%s'", key.c_str());
        return geometry_msgs::msg::PoseStamped();
    }

    // DEBUG: report the pose actually received from the key_pose service
    RCLCPP_INFO(this->get_logger(),
        "[DEBUG] get_key_pose('%s') received pose: frame_id=%s x=%.4f y=%.4f z=%.4f",
        key.c_str(),
        response->pose.header.frame_id.c_str(),
        response->pose.pose.position.x,
        response->pose.pose.position.y,
        response->pose.pose.position.z);

    return response->pose;
}
// Static extrinsic calibration: camera pose relative to end-effector frame.
// EDIT these numbers to match your actual mount.
static Eigen::Isometry3d T_eef_cam()
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

    // Translation: camera origin relative to eef origin, in eef-local axes (meters)
    // Think of 4x4 matrix (tl 3x3 is for rotation) this is the far right column of translations. 
    T.translation() << 0.0, -0.02, -0.1; // Translation vector to go from camera to stick measured in camera frame (x is horizontal, y is vertical (+ve is down), z is depth) so camera is 2cm up and 10cm further than pokey stick tip :) 

    // Flips camera axis to eef axis 
    // Confirmed through RVIZ: Check TF directions -> eef frame is different than base frame. 
    T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
    return T;
}

geometry_msgs::msg::PoseStamped PoseSubscriberMover::camera_pose_to_base( 
    const geometry_msgs::msg::Pose & pose_in_cam)
{
    Eigen::Isometry3d T_cam_target;
    tf2::fromMsg(pose_in_cam, T_cam_target);

    Eigen::Isometry3d T_base_eef;
    tf2::fromMsg(home_pose_.pose, T_base_eef);

    Eigen::Isometry3d T_base_target = T_base_eef * T_eef_cam() * T_cam_target; // Multiplies matrices for camera frame, eef frame, and base frame to get camera frame to base frame. 

    
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id = home_pose_.header.frame_id;
    result.pose = tf2::toMsg(T_base_target); // This is returning the base target this is what needs to change specifically. 

    RCLCPP_INFO(this->get_logger(), "!!!INFORMATION!!!: x = %f, y = %f, z = %f ", result.pose.position.x, result.pose.position.y, result.pose.position.z); 
    target_poses_.header.frame_id = result.header.frame_id;
    target_poses_.header.stamp = this->now();
    target_poses_.poses.push_back(result.pose);
    target_keys_.push_back(current_key_);
    target_poses_pub_->publish(target_poses_);

    std::ostringstream ss;
    ss << std::fixed << std::setprecision(4)
       << "\n  #  key        x        y        z\n";
    for (size_t i = 0; i < target_poses_.poses.size(); ++i) {
        const auto & p = target_poses_.poses[i].position;
        ss << std::setw(3) << i << "   '" << target_keys_[i] << "'"
           << std::setw(9) << p.x << std::setw(9) << p.y << std::setw(9) << p.z << "\n";
    }
    RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    return result;
}

void PoseSubscriberMover::string_callback(const std_msgs::msg::String::SharedPtr msg)
{
    RCLCPP_INFO(this->get_logger(), "[DEBUG] string_callback received: '%s'", msg->data.c_str());

    if (!move_group_) {
        RCLCPP_WARN(this->get_logger(), "[DEBUG] string_callback: move_group_ not yet initialized, ignoring message");
        return;
    }
    if (is_typing_.exchange(true)) {
        RCLCPP_WARN(this->get_logger(), "Already typing, ignoring new string");
        return;
    }

    std::string text = msg->data; // this is the input string 

    RCLCPP_INFO(this->get_logger(), "[DEBUG] Starting typing_thread_ for text of length %zu", text.size());

    typing_thread_ = std::thread([this, text]() {
        for (char c : text) {
            std::string key(1, c);
            RCLCPP_INFO(this->get_logger(), "Requesting key: %s", key.c_str());

            auto pose = get_key_pose(key); // STEP 1: 
            if (pose.header.frame_id.empty()) {
                RCLCPP_WARN(this->get_logger(), "Skipping key '%s'", key.c_str());
                continue;
            }

            RCLCPP_INFO(this->get_logger(), "[DEBUG] Got valid pose for key '%s', calling plan_and_execute()", key.c_str());       
            // Check that there is no blocking and that characters will just come through w/out delay
            current_key_ = c; 
            if (plan_and_execute(pose)) { // STEP 2: 
                RCLCPP_INFO(this->get_logger(), "[DEBUG] plan_and_execute() returned true for key '%s', calling back_off()", key.c_str());
                //back_off(pose); // STEP 3: 
            } else {
                RCLCPP_INFO(this->get_logger(), "[DEBUG] plan_and_execute() returned false for key '%s', skipping back_off()", key.c_str());
            }
        }
        RCLCPP_INFO(this->get_logger(), "[DEBUG] typing_thread_ finished processing text, clearing is_typing_");
        is_typing_.store(false);
    });
    typing_thread_.detach();
}

struct ConstraintGuard {
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> mg;
    ~ConstraintGuard() { mg->clearPathConstraints(); }
};

bool PoseSubscriberMover::move_to_xyz(double x, double y, double z)
{
    ConstraintGuard guard{move_group_};
    moveit_msgs::msg::JointConstraint jc;
    jc.joint_name = "base_rotation";      // Replace with your URDF joint name
    jc.position = 0.0;              // Center of the allowed range
    jc.tolerance_above = 0.5;       // Max allowed: 0.0 + 0.5 = +0.5 rad
    jc.tolerance_below = 0.5;       // Min allowed: 0.0 - 0.5 = -0.5 rad
    jc.weight = 1.0;                // Priority weight (0.0 to 1.0)

    // 2. Wrap it in a Constraints message and apply as a path constraint
    moveit_msgs::msg::Constraints path_constraints;
    path_constraints.name = "joint_1_range_limit";
    path_constraints.joint_constraints.push_back(jc);
    move_group_->setPathConstraints(path_constraints);
    move_group_->setStartStateToCurrentState();
    move_group_->setPositionTarget(x, y, z);
    move_group_->setGoalTolerance(0.01);
    move_group_->setPlanningTime(5.0);

    moveit::planning_interface::MoveGroupInterface::Plan p1;
    if (move_group_->plan(p1) != moveit::core::MoveItErrorCode::SUCCESS) return false;

    const auto& jt = p1.trajectory_.joint_trajectory;
    std::map<std::string, double> goal;
    for (size_t i = 0; i < jt.joint_names.size(); ++i)
        goal[jt.joint_names[i]] = jt.points.back().positions[i];

    double wrist = goal["shoulder_joint"] + goal["elbow_joint"];
    if (std::abs(wrist) > 1.57) {
        RCLCPP_WARN(get_logger(), "wrist_pitch %.2f exceeds limit", wrist);
        return false;
    }
    goal["wrist_pitch"] = wrist - 1.57; // Will not be -1.57 in real arm. Just change that value to 0 for actual orientation.  
    goal["wrist_roll"]  = 0.0;

    move_group_->setStartStateToCurrentState();
    move_group_->setJointValueTarget(goal);
    moveit::planning_interface::MoveGroupInterface::Plan p2;
    if (move_group_->plan(p2) != moveit::core::MoveItErrorCode::SUCCESS) return false;
    return move_group_->execute(p2) == moveit::core::MoveItErrorCode::SUCCESS;
}

bool PoseSubscriberMover::plan_and_execute(const geometry_msgs::msg::PoseStamped& pose_msg)
{
    auto t = camera_pose_to_base(pose_msg.pose).pose.position; 
    bool ok = move_to_xyz(t.x, t.y, t.z);
    if (ok) { rclcpp::sleep_for(std::chrono::seconds(1)); ok = move_to_xyz(t.x + 0.02, t.y, t.z); }
    if (ok) { rclcpp::sleep_for(std::chrono::seconds(1)); ok = move_to_xyz(t.x, t.y, t.z); }
    return ok;
}
/*
void PoseSubscriberMover::back_off(geometry_msgs::msg::PoseStamped_ pose)
{
    geometry_msgs::msg::PoseStamped current_pose = pose;
    RCLCPP_INFO(this->get_logger(), "[DEBUG] back_off() called, targeting location {%f,%f,%f}", current_pose.pose.position.x - 0.1, current_pose.pose.position.y, current_pose.pose.position.z);
    move_to_xyz(current_pose.pose.position.x - 0.1, current_pose.pose.position.y, current_pose.pose.position.z);
}
    7
*/
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PoseSubscriberMover>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() {
        RCLCPP_INFO(rclcpp::get_logger("moveit_testing_main"), "[DEBUG] main executor spin thread started");
        executor.spin();
        RCLCPP_INFO(rclcpp::get_logger("moveit_testing_main"), "[DEBUG] main executor spin thread exiting");
    });
    node->init_moveit();
    spinner.join();
    rclcpp::shutdown();
    return 0;
}