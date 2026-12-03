#include <rclcpp/rclcpp.hpp>

#include "prizm_interfaces/msg/hitech_status.hpp"

class StateEstimator : public rclcpp::Node {
   private:
   public:
    StateEstimator() : Node("StateEstimator") {}
    StateEstimator(std::string& nodeName, rclcpp::NodeOptions& options);
};
