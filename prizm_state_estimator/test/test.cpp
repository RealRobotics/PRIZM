#include <gtest/gtest.h>

#include "prizm_state_estimator/state_estimator.hpp"

class RclCppFixture {
   public:
    RclCppFixture(int a, char** v) { rclcpp::init(a, v); }
    RclCppFixture() { rclcpp::init(0, nullptr); }
    ~RclCppFixture() { rclcpp::shutdown(); }
};

class TestStateEstimator : public ::testing::Test {
   protected:
    void SetUp();
    void spin();
    void TearDown();

    std::shared_ptr<StateEstimator> node;

   private:
    std::string nodeName = "state_estimator_test";
    std::string paramNamespace = "state_estimator";

   public:
};

void TestStateEstimator::SetUp() {
    rclcpp::NodeOptions options;
    // TEST_PARAMS_FILE (config/test_driver.yaml) is set in CMakeLists.txt
    options.arguments({"--ros-args", "--params-file", TEST_PARAMS_FILE});

    node = std::make_shared<StateEstimator>(nodeName, options);
}

void TestStateEstimator::TearDown() { node.reset(); }
