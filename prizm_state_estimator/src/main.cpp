#include "prizm_state_estimator/state_estimator.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    std::string nodeName = "state_estimator";

    auto driver = std::make_shared<StateEstimator>(nodeName, options);

    rclcpp::spin(driver);

    rclcpp::shutdown();

    return 0;
}
