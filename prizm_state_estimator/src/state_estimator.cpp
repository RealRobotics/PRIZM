#include "prizm_state_estimator/state_estimator.hpp"

StateEstimator::StateEstimator(std::string& nodeName,
                               rclcpp::NodeOptions& options)
    : Node(nodeName, options) {
    initParameters();
}

void StateEstimator::initParameters() {}
