#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "prizm_interfaces/msg/hitech_status.hpp"

using TransformStamped = geometry_msgs::msg::TransformStamped;

class StateEstimator : public rclcpp::Node {
   private:
    // initialisers
    void initParameters();

    std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;

   public:
    StateEstimator() : Node("StateEstimator") {}
    StateEstimator(std::string& nodeName, rclcpp::NodeOptions& options);
};
