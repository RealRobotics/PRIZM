#include <gtest/gtest.h>

#include <hitech_bindings/hitech_bindings.hpp>
// Take in argc and argv if you want to get_parameters for node
class RclCppFixture {
   public:
    RclCppFixture(int a, char** v) { rclcpp::init(a, v); }
    RclCppFixture() { rclcpp::init(0, nullptr); }
    ~RclCppFixture() { rclcpp::shutdown(); }
};

class TestMotorDriver : public ::testing::Test {
   protected:
    void SetUp();
    void spin();
    void TearDown();

    std::shared_ptr<HitechBindings> node_;

   private:
    std::string nodeName = "motor_driver_test";
    std::string paramNamespace_ = "motor_driver";

   public:
    void PublishWrongNumberPos();
};

void TestMotorDriver::SetUp() {
    rclcpp::NodeOptions options;
    // TEST_PARAMS_FILE (config/test_driver.yaml) is set in CMakeLists.txt
    options.arguments({"--ros-args", "--params-file", TEST_PARAMS_FILE});

    node_ = std::make_shared<HitechBindings>(nodeName, options);
}

void TestMotorDriver::TearDown() {
    node_.reset();
    // rclcpp::shutdown();
}

TEST_F(TestMotorDriver, InitContainers) {
    auto servo_it = node_->servoMap_.find(0x10);
    auto motor_it = node_->motorMap_.find(0x06);
    ASSERT_EQ(servo_it != node_->servoMap_.end(), true);
    ASSERT_EQ(motor_it != node_->motorMap_.end(), false);
}

TEST_F(TestMotorDriver, BuildSingleInstruction) {
    auto res = node_->singleWriteBuilder(WriteTasks::NEW_POSITION, 0x10, 200);
    ASSERT_EQ(res.at(0), 'w');
    ASSERT_EQ(res.at(1), 0x10);
    ASSERT_EQ(res.at(2), WriteTasks::NEW_POSITION);
    ASSERT_EQ(res.at(3), 0xC8);
    ASSERT_EQ(res.at(4), 0x00);
}

TEST_F(TestMotorDriver, ReadSinglePos) {
    uint8Arr data;
    data.data =
        std::vector<uint8_t>{'v', 0x10, ReadTasks::POSITION, 0xA8, 0x16};
    node_->singleReadHandler(data);
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
}

TEST_F(TestMotorDriver, ReadPosTurn) {
    uint8Arr data;
    data.data = std::vector<uint8_t>{
        'v', 0x10, ReadTasks::POSITION, 0xA8, 0x16, ReadTasks::TURN, 0x01, 00};
    node_->doubleReadHandler(data);
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
    ASSERT_EQ(node_->servoMap_[0x10].currTurn, 1);
}

// receiveBytes: frames arrive over serial/UDP in arbitrary chunks
TEST_F(TestMotorDriver, ReceiveTwoFramesInOneChunk) {
    node_->receiveBytes(std::vector<uint8_t>{
        'v', 0x10, ReadTasks::POSITION, 0xA8, 0x16,  // servo 0x10
        'V', 0x21, ReadTasks::POSITION, 0x10, 0x00, ReadTasks::TURN, 0x02,
        0x00});  // servo 0x21
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
    ASSERT_EQ(node_->servoMap_[0x21].currAngle, 16);
    ASSERT_EQ(node_->servoMap_[0x21].currTurn, 2);
}

TEST_F(TestMotorDriver, ReceiveFrameSplitAcrossChunks) {
    node_->receiveBytes(std::vector<uint8_t>{'V', 0x10, ReadTasks::POSITION});
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 0);  // incomplete: no update
    node_->receiveBytes(
        std::vector<uint8_t>{0xA8, 0x16, ReadTasks::TURN, 0x01, 0x00});
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
    ASSERT_EQ(node_->servoMap_[0x10].currTurn, 1);
}

TEST_F(TestMotorDriver, ReceiveSkipsJunkBeforeFrame) {
    node_->receiveBytes(std::vector<uint8_t>{'H', 'i', '\n', 0x00, 'v', 0x10,
                                             ReadTasks::POSITION, 0xA8, 0x16});
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
}

TEST_F(TestMotorDriver, ReceiveSkipsUnknownId) {
    // 'v' followed by an id we don't have is treated as junk, and the real
    // frame right after it is still parsed.
    node_->receiveBytes(std::vector<uint8_t>{
        'v', 0x55, ReadTasks::POSITION, 0x01, 0x00,  // unknown servo
        'v', 0x10, ReadTasks::POSITION, 0xA8, 0x16});
    ASSERT_EQ(node_->servoMap_.count(0x55), 0u);
    ASSERT_EQ(node_->servoMap_[0x10].currAngle, 5800);
}

TEST_F(TestMotorDriver, BoundsChecks) {
    bool lower_check =
        node_->checkLowerLimit(0, node_->servoMap_.at(0x10).servoMin);

    int hex_from_angle = 500 / 90 * 4096;

    bool upper_check = node_->checkUpperLimit(
        hex_from_angle, node_->servoMap_.at(0x10).servoMax);

    ASSERT_EQ(lower_check, false);
    ASSERT_EQ(upper_check, false);
}

TEST_F(TestMotorDriver, PwmLimits) {
    ASSERT_EQ(node_->servoMap_.at(0x10).torqueMax, 4095);
    ASSERT_EQ(node_->servoMap_.at(0x21).torqueMax, 3276);
}

int main(int argc, char* argv[]) {
    testing::InitGoogleTest(&argc, argv);
    RclCppFixture g_rclcppfixture(argc, argv);
    return RUN_ALL_TESTS();
}
