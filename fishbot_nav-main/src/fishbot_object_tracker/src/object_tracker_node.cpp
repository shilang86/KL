#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>
#include <cmath>

// 目标结构体
struct ObjectTarget {
  double x;           // x坐标
  double y;           // y坐标
  double distance;    // 距离
  double angle;       // 角度
  rclcpp::Time last_seen;  // 最后看到的时间
  int consecutive_detections;  // 连续检测次数
};

class ObjectTrackerNode : public rclcpp::Node
{
private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tracking_status_publisher_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_to_pose_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  std::vector<ObjectTarget> tracked_objects_;  // 跟踪的目标列表
  ObjectTarget current_target_;  // 当前跟踪的目标
  bool is_tracking_ = false;
  rclcpp::Time last_detection_time_;
  double target_distance_threshold_ = 0.5;
  double target_angle_threshold_ = 0.2;
  double max_detection_distance_ = 3.0;
  double min_detection_distance_ = 0.3;
  double object_match_threshold_ = 0.3;  // 目标匹配阈值
  int min_consecutive_detections_ = 3;  // 最小连续检测次数
  double target_lifetime_ = 2.0;  // 目标生命周期（秒）
  
public:
  ObjectTrackerNode() : Node("object_tracker_node")
  {
    scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", 10, std::bind(&ObjectTrackerNode::scan_callback, this, std::placeholders::_1));
    
    target_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "tracked_target_pose", 10);
    
    tracking_status_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
      "tracking_status", 10);
    
    nav_to_pose_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose");
    
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    this->declare_parameter("target_distance_threshold", 0.5);
    this->declare_parameter("target_angle_threshold", 0.2);
    this->declare_parameter("max_detection_distance", 3.0);
    this->declare_parameter("min_detection_distance", 0.3);
    this->declare_parameter("object_match_threshold", 0.3);
    this->declare_parameter("min_consecutive_detections", 3);
    this->declare_parameter("target_lifetime", 2.0);
    
    this->get_parameter("target_distance_threshold", target_distance_threshold_);
    this->get_parameter("target_angle_threshold", target_angle_threshold_);
    this->get_parameter("max_detection_distance", max_detection_distance_);
    this->get_parameter("min_detection_distance", min_detection_distance_);
    this->get_parameter("object_match_threshold", object_match_threshold_);
    this->get_parameter("min_consecutive_detections", min_consecutive_detections_);
    this->get_parameter("target_lifetime", target_lifetime_);
  }
  
private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 处理激光雷达数据，检测目标
    auto detected_objects = detect_objects(msg);
    
    // 更新跟踪的目标列表
    update_tracked_objects(detected_objects);
    
    // 选择最佳目标进行跟踪
    auto target_pose = select_best_target(msg->header.frame_id);
    
    if (target_pose)
    {
      // 发布目标位置
      target_pose_publisher_->publish(*target_pose);
      
      // 更新跟踪状态
      is_tracking_ = true;
      last_detection_time_ = this->now();
      
      // 发布跟踪状态
      auto status_msg = std_msgs::msg::Bool();
      status_msg.data = true;
      tracking_status_publisher_->publish(status_msg);
      
      // 发送导航目标
      send_navigation_goal(*target_pose);
    }
    else
    {
      // 检查是否失去目标
      if (is_tracking_ && (this->now() - last_detection_time_).seconds() > target_lifetime_)
      {
        is_tracking_ = false;
        auto status_msg = std_msgs::msg::Bool();
        status_msg.data = false;
        tracking_status_publisher_->publish(status_msg);
      }
    }
  }
  
  // 检测激光雷达数据中的目标
  std::vector<ObjectTarget> detect_objects(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::vector<ObjectTarget> objects;
    
    // 扫描激光雷达数据
    for (size_t i = 0; i < msg->ranges.size(); i++)
    {
      double distance = msg->ranges[i];
      if (distance > min_detection_distance_ && distance < max_detection_distance_ && distance < msg->range_max)
      {
        // 计算目标的角度
        double angle = msg->angle_min + i * msg->angle_increment;
        
        // 转换为机器人坐标系中的位置
        double x = distance * cos(angle);
        double y = distance * sin(angle);
        
        // 创建目标对象
        ObjectTarget object;
        object.x = x;
        object.y = y;
        object.distance = distance;
        object.angle = angle;
        object.last_seen = this->now();
        object.consecutive_detections = 1;
        
        objects.push_back(object);
      }
    }
    
    return objects;
  }
  
  // 更新跟踪的目标列表
  void update_tracked_objects(const std::vector<ObjectTarget>& detected_objects)
  {
    // 移除过期的目标
    auto now = this->now();
    tracked_objects_.erase(
      std::remove_if(tracked_objects_.begin(), tracked_objects_.end(),
        [this, now](const ObjectTarget& obj) {
          return (now - obj.last_seen).seconds() > target_lifetime_;
        }),
      tracked_objects_.end());
    
    // 匹配检测到的目标与已跟踪的目标
    std::vector<bool> matched(detected_objects.size(), false);
    
    for (auto& tracked_obj : tracked_objects_)
    {
      double min_distance = object_match_threshold_;
      int best_match_index = -1;
      
      for (size_t i = 0; i < detected_objects.size(); i++)
      {
        if (!matched[i])
        {
          double distance = std::hypot(
            detected_objects[i].x - tracked_obj.x,
            detected_objects[i].y - tracked_obj.y);
          
          if (distance < min_distance)
          {
            min_distance = distance;
            best_match_index = i;
          }
        }
      }
      
      if (best_match_index != -1)
      {
        // 更新已跟踪的目标
        tracked_obj.x = detected_objects[best_match_index].x;
        tracked_obj.y = detected_objects[best_match_index].y;
        tracked_obj.distance = detected_objects[best_match_index].distance;
        tracked_obj.angle = detected_objects[best_match_index].angle;
        tracked_obj.last_seen = this->now();
        tracked_obj.consecutive_detections++;
        matched[best_match_index] = true;
      }
    }
    
    // 添加新的目标
    for (size_t i = 0; i < detected_objects.size(); i++)
    {
      if (!matched[i])
      {
        tracked_objects_.push_back(detected_objects[i]);
      }
    }
  }
  
  // 选择最佳目标进行跟踪
  std::optional<geometry_msgs::msg::PoseStamped> select_best_target(const std::string& frame_id)
  {
    if (tracked_objects_.empty())
    {
      return std::nullopt;
    }
    
    // 选择连续检测次数最多的目标
    ObjectTarget best_target = tracked_objects_[0];
    for (const auto& obj : tracked_objects_)
    {
      if (obj.consecutive_detections > best_target.consecutive_detections)
      {
        best_target = obj;
      }
      else if (obj.consecutive_detections == best_target.consecutive_detections)
      {
        // 如果连续检测次数相同，选择距离最近的
        if (obj.distance < best_target.distance)
        {
          best_target = obj;
        }
      }
    }
    
    // 只有连续检测次数达到阈值的目标才被认为是有效的
    if (best_target.consecutive_detections < min_consecutive_detections_)
    {
      return std::nullopt;
    }
    
    // 创建目标 pose
    auto target_pose = geometry_msgs::msg::PoseStamped();
    target_pose.header.frame_id = frame_id;
    target_pose.header.stamp = this->now();
    target_pose.pose.position.x = best_target.x;
    target_pose.pose.position.y = best_target.y;
    target_pose.pose.position.z = 0.0;
    
    // 计算朝向目标的姿态
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, best_target.angle);
    target_pose.pose.orientation.x = quaternion.x();
    target_pose.pose.orientation.y = quaternion.y();
    target_pose.pose.orientation.z = quaternion.z();
    target_pose.pose.orientation.w = quaternion.w();
    
    current_target_ = best_target;
    return target_pose;
  }
  
  void send_navigation_goal(const geometry_msgs::msg::PoseStamped& target_pose)
  {
    // 转换目标 pose 到 map 坐标系
    geometry_msgs::msg::PoseStamped map_target_pose;
    try
    {
      tf_buffer_->transform(target_pose, map_target_pose, "map", tf2::durationFromSec(1.0));
    }
    catch (tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "Transform exception: %s", ex.what());
      return;
    }
    
    // 创建导航目标
    auto goal_msg = nav2_msgs::action::NavigateToPose::Goal();
    goal_msg.pose = map_target_pose;
    
    // 发送导航目标
    auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback = 
      [this](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Navigation goal was rejected by server");
        } else {
          RCLCPP_INFO(this->get_logger(), "Navigation goal accepted by server, waiting for result");
        }
      };
    
    send_goal_options.result_callback = 
      [this](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Navigation goal succeeded");
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Navigation goal was aborted");
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_ERROR(this->get_logger(), "Navigation goal was canceled");
            break;
          default:
            RCLCPP_ERROR(this->get_logger(), "Navigation goal failed with unknown code");
            break;
        }
      };
    
    nav_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ObjectTrackerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
