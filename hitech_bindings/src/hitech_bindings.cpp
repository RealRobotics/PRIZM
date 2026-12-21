#include "hitech_bindings/hitech_bindings.hpp"

HitechBindings::HitechBindings(std::string& nodeName,
                               rclcpp::NodeOptions& options)
    : Node(nodeName, options) {
    initParameters();
    initContainers();
    initSubscribers();
    initPublishers();
    initServices();
    // zeroServos() and torqueLimits() are sent from onWriteMatched_ once the
    // bridge has subscribed; publishing here would be dropped.
}

// Zeroing on exit is done from a pre-shutdown callback in main: by the time
// the destructor runs the context is invalid and publishes are dropped.
HitechBindings::~HitechBindings() = default;

void HitechBindings::initParameters() {
    // number of instances parameters
    auto num_motors_map =
        std::map<std::string, int>{{"num_servos", 1}, {"num_motors", 1}};

    this->declare_parameters(paramNamespace_, num_motors_map);
    numServos_ = this->get_parameter(paramNamespace_ + ".num_servos").as_int();
    numMotors_ = this->get_parameter(paramNamespace_ + ".num_motors").as_int();

    // limits parameters
    auto servo_limits_map = std::map<std::string, std::vector<int64_t>>{
        {"servo_mins", std::vector<int64_t>()},
        {"servo_maxs", std::vector<int64_t>()},
        {"servo_zeros", std::vector<int64_t>()},
        {"pwm_max", std::vector<int64_t>()},
        {"stall_current", std::vector<int64_t>()}};

    auto motor_parameter_map = std::map<std::string, std::vector<int64_t>>{
        {"speed_mins", std::vector<int64_t>()},
        {"speed_maxs", std::vector<int64_t>()},
    };

    this->declare_parameters(paramNamespace_, servo_limits_map);
    this->declare_parameters(paramNamespace_, motor_parameter_map);

    servoMins_ =
        this->get_parameter(paramNamespace_ + ".servo_mins").as_integer_array();
    servoMaxs_ =
        this->get_parameter(paramNamespace_ + ".servo_maxs").as_integer_array();
    servoZeros_ = this->get_parameter(paramNamespace_ + ".servo_zeros")
                      .as_integer_array();

    speedMins_ =
        this->get_parameter(paramNamespace_ + ".speed_mins").as_integer_array();
    speedMaxs_ =
        this->get_parameter(paramNamespace_ + ".speed_maxs").as_integer_array();

    torqueMaxs_ =
        this->get_parameter(paramNamespace_ + ".pwm_max").as_integer_array();

    stallCurrents_ = this->get_parameter(paramNamespace_ + ".stall_current")
                         .as_integer_array();

    // instances IDs parameters
    auto ids_parameter_map = std::map<std::string, std::vector<int64_t>>{
        {"servo_ids", std::vector<int64_t>()},
        {"motor_ids", std::vector<int64_t>()},
    };
    this->declare_parameters(paramNamespace_, ids_parameter_map);
    servoIds_ =
        this->get_parameter(paramNamespace_ + ".servo_ids").as_integer_array();
    motorIds_ =
        this->get_parameter(paramNamespace_ + ".motor_ids").as_integer_array();
}

void HitechBindings::initContainers() {
    auto op_mode_map = std::map<uint8_t, uint8_t>();

    try {
        if (numServos_ != (int)servoIds_.size()) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Mismatch in number of servos: %d and number of servo ids: %d",
                numServos_, (int)servoIds_.size());
            throw std::runtime_error("ServoNumMismatch");
        } else if (numServos_ != (int)servoMins_.size() ||
                   numServos_ != (int)servoMaxs_.size() ||
                   numServos_ != (int)servoZeros_.size() ||
                   numServos_ != (int)torqueMaxs_.size() ||
                   numServos_ != (int)stallCurrents_.size()) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Mismatch in number of servos: %d and number of "
                "limits: Min %d Max %d Zero %d, PWM Max %d Stall Current %d",
                numServos_, (int)servoMins_.size(), (int)servoMaxs_.size(),
                (int)servoZeros_.size(), (int)torqueMaxs_.size(),
                (int)stallCurrents_.size());
            throw std::runtime_error("ServoLimitsNumMismatch");
        } else {
            hitechData servo_default;
            servo_default.run_mode = RunMode::MULTI_TURN;
            for (int i = 0; i < numServos_; i++) {
                servo_default.servoMin = degToPosHex(servoMins_.at(i));
                servo_default.servoMax = degToPosHex(servoMaxs_.at(i));
                servo_default.current_limit = stallCurrents_.at(i);
                /**
                 * @note yes we are not calling degToPosHex on purpose here.
                 * We are checking the min and max positions every time we
                 * receive an input, while the zeros are never checked against.
                 * Rather, the zeros are used at startup and shutdown so it's
                 * easier to directly translate them into deg,turn pairs in the
                 * function that handles them instead of storing them in full
                 * hex form for comparisons, which is what the min/max pair
                 * needs.
                 */
                servo_default.servoZero = servoZeros_.at(i);
                servo_default.torqueMax =
                    torqueMaxs_.at(i) * 4095 / 100;  // mapping this to 0 - 4095
                servoMap_.insert({{servoIds_[i], servo_default}});
                op_mode_map.insert({servoIds_[i], servo_default.run_mode});
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
    }

    try {
        if (numMotors_ != (int)motorIds_.size()) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Mismatch in number of motors: %d and number of motor ids: %d",
                numMotors_, (int)motorIds_.size());
            throw std::runtime_error("MotorNumMismatch");
        } else {
            hitechData motor_default;
            motor_default.run_mode = RunMode::SPEED;
            for (int i = 0; i < numMotors_; i++) {
                motorMap_.insert({motorIds_[i], motor_default});
                op_mode_map.insert({motorIds_[i], motor_default.run_mode});
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
    }
    // summary of instanatiation
    // RCLCPP_INFO(this->get_logger(),
    //             "I have instantiated %d servos and %d motors.", numServos_,
    //             numMotors_);
}

void HitechBindings::initSubscribers() {
    serialSub_ = this->create_subscription<uint8Arr>(
        "serial_read", 10,
        std::bind(&HitechBindings::serialReadCB_, this, std::placeholders::_1));

    // Feather reached through the Navigator's UDP bridge (udp_driver)
    udpSub_ = this->create_subscription<udpPacket>(
        "udp_read", 10,
        std::bind(&HitechBindings::udpReadCB_, this, std::placeholders::_1));

    hitechPosSub_ = this->create_subscription<HitechPosition>(
        "/position_input", 10,
        std::bind(&HitechBindings::posSubCB_, this, std::placeholders::_1));
}

void HitechBindings::initServices() {
    // setAngleSrv_ = this->create_service<SetHitechAngle>(
    //     "/set_angle", std::bind(&HitechBindings::setAngleCB_, this,
    //                             std::placeholders::_1,
    //                             std::placeholders::_2));

    setStreamSrv_ = this->create_service<SetStreamRegisters>(
        "/set_stream_params",
        std::bind(&HitechBindings::setStreamCB_, this, std::placeholders::_1,
                  std::placeholders::_2));
    setPositionSrv_ = this->create_service<SetHitechPosition>(
        "/set_position",
        std::bind(&HitechBindings::setPositionCB_, this, std::placeholders::_1,
                  std::placeholders::_2));
    releaseEStopSrv_ = this->create_service<ReleaseEStop>(
        "/release_e_stop",
        std::bind(&HitechBindings::releaseEStopCB_, this, std::placeholders::_1,
                  std::placeholders::_2));
}

void HitechBindings::initPublishers() {
    // anglePub_ = this->create_publisher<HitechAngle>("HitechData", 10);
    positionPub_ = this->create_publisher<HitechPosition>("HitechPosition", 10);
    rclcpp::PublisherOptions write_options;
    write_options.event_callbacks.matched_callback = std::bind(
        &HitechBindings::onWriteMatched_, this, std::placeholders::_1);
    serialPub_ =
        this->create_publisher<uint8Arr>("/serial_write", 10, write_options);
    udpPub_ = this->create_publisher<udpPacket>("udp_write", 10, write_options);
    statusPub_ = this->create_publisher<HitechStatus>("HitechStatus", 10);
}

void HitechBindings::onWriteMatched_(rclcpp::MatchedInfo& info) {
    if (info.current_count_change > 0 && !startupSent_) {
        startupSent_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Write bridge connected, zeroing servos and setting "
                    "torque limits");
        zeroServos();
        torqueLimits();
    }
}

void HitechBindings::zeroServos() {
    for (auto const& [key, val] : servoMap_) {
        uint16_t zero_angle = degToAngleHex(val.servoZero);
        uint16_t zero_turn = degToTurnHex(val.servoZero);
        publishSerialCommand(doubleWriteBuilder(WriteTasks::NEW_POSITION,
                                                WriteTasks::NEW_TURN, key,
                                                zero_angle, zero_turn));
    }
}

void HitechBindings::torqueLimits() {
    for (auto const& [key, val] : servoMap_) {
        setTorqueLimit(key, val.torqueMax);
    }
}

std::vector<uint8_t> HitechBindings::singleWriteBuilder(WriteTasks task, int id,
                                                        int target) {
    std::vector<uint8_t> output(5);
    output.at(4) = target >> 8;      // low byte
    output.at(3) = (target & 0xFF);  // high byte
    output.at(2) = task;
    output.at(1) = id;
    output.at(0) = 'w';

    // @todo publish this downstream
    return output;
}

std::vector<uint8_t> HitechBindings::doubleWriteBuilder(WriteTasks task1,
                                                        WriteTasks task2,
                                                        int id, int target1,
                                                        int target2) {
    std::vector<uint8_t> output(8);
    output.at(7) = target2 >> 8;      // low byte
    output.at(6) = (target2 & 0xFF);  // high byte
    output.at(5) = task2;
    output.at(4) = target1 >> 8;      // low byte
    output.at(3) = (target1 & 0xFF);  // high byte
    output.at(2) = task1;
    output.at(1) = id;
    output.at(0) = 'W';

    return output;
}

void HitechBindings::serialReadCB_(const uint8Arr& msg) {
    receiveBytes(msg.data);
}

void HitechBindings::udpReadCB_(const udpPacket& msg) {
    receiveBytes(msg.data);
}

void HitechBindings::receiveBytes(const std::vector<uint8_t>& bytes) {
    rxBuf_.insert(rxBuf_.end(), bytes.begin(), bytes.end());

    size_t skipped = 0;
    while (!rxBuf_.empty()) {
        size_t frame_len = 0;
        if (rxBuf_[0] == 'V') {
            frame_len = 8;  // double read
        } else if (rxBuf_[0] == 'v') {
            frame_len = 5;  // single read
        }
        // A header byte can also appear inside data, so only accept it when
        // the id that follows is one we know.
        bool plausible = frame_len != 0;
        if (plausible && rxBuf_.size() >= 2) {
            uint8_t id = rxBuf_[1];
            plausible = servoMap_.count(id) || motorMap_.count(id);
        }
        if (!plausible) {
            rxBuf_.erase(rxBuf_.begin());
            skipped++;
            continue;
        }
        if (rxBuf_.size() < frame_len) {
            break;  // wait for the rest of the frame
        }

        uint8Arr frame;
        frame.data.assign(rxBuf_.begin(), rxBuf_.begin() + frame_len);
        rxBuf_.erase(rxBuf_.begin(), rxBuf_.begin() + frame_len);
        if (frame_len == 8) {
            doubleReadHandler(frame);
        } else {
            singleReadHandler(frame);
        }
    }

    if (skipped) {
        RCLCPP_WARN(this->get_logger(),
                    "Skipped %zu byte(s) that were not part of a valid frame",
                    skipped);
    }
    if (rxBuf_.size() > RX_BUF_MAX) {
        RCLCPP_ERROR(this->get_logger(),
                     "Receive buffer overflow, dropping %zu byte(s)",
                     rxBuf_.size());
        rxBuf_.clear();
    }
    publishServoInfo();
}

void HitechBindings::singleReadHandler(const uint8Arr& msg) {
    int servo_id = msg.data.at(1);
    int reg = msg.data.at(2);
    int data = msg.data.at(4) * 256 + msg.data.at(3);
    readHandler(servo_id, reg, data);
}

void HitechBindings::doubleReadHandler(const uint8Arr& msg) {
    int servo_id = msg.data.at(1);
    int reg1 = msg.data.at(2);
    int data1 = msg.data.at(4) * 256 + msg.data.at(3);
    int reg2 = msg.data.at(5);
    int data2 = msg.data.at(7) * 256 + msg.data.at(6);
    readHandler(servo_id, reg1, data1);
    readHandler(servo_id, reg2, data2);
}

void HitechBindings::readHandler(uint8_t servo_id, uint8_t addr, int16_t data) {
    if (servoMap_.find(servo_id) != servoMap_.end()) {
        switch (addr) {
            case ReadTasks::POSITION:
                servoMap_[servo_id].currAngle = data;
                break;
            case ReadTasks::TURN:
                servoMap_[servo_id].currTurn = data;
                break;
            case ReadTasks::VOLTAGE:
                servoMap_[servo_id].voltage = data;
                break;
            case ReadTasks::TORQUE:
                servoMap_[servo_id].torque = data;
                break;
            case ReadTasks::CURRENT:
                servoMap_[servo_id].current = data;
                if (data > servoMap_[servo_id].current_limit) {
                    servoMap_[servo_id].stalling = true;
                }
                break;
            default:
                RCLCPP_ERROR(this->get_logger(),
                             "Read register 0x%X is not in implemented list. "
                             "Check the ReadTasks enum.",
                             addr);
                break;
        }
    } else {
        RCLCPP_ERROR(this->get_logger(),
                     "Servo id read was not in the list of instantiated "
                     "servos. Printing the values only");
    }
}

void HitechBindings::publishServoInfo() {
    HitechStatus status;
    status.size = numServos_;
    status.motor_id.resize(numServos_);
    status.motor_pos.resize(numServos_);
    status.motor_angle.resize(numServos_);
    status.motor_turn.resize(numServos_);
    status.pwm.resize(numServos_);
    status.voltage.resize(numServos_);
    status.current.resize(numServos_);
    status.stalling.resize(numServos_);

    int counter = 0;
    for (auto& [key, val] : servoMap_) {
        val.currPos = val.currAngle + val.currTurn * 4 * 4096;
        status.motor_angle.at(counter) = val.currAngle;
        status.motor_turn.at(counter) = val.currTurn;
        status.motor_pos.at(counter) = val.currPos;
        status.motor_id.at(counter) = key;
        status.pwm.at(counter) = val.torque;
        status.voltage.at(counter) = val.voltage;
        status.current.at(counter) = val.current;
        status.stalling.at(counter) = val.stalling;
        counter++;
    }

    statusPub_->publish(status);
}

void HitechBindings::publishSerialCommand(std::vector<uint8_t> message) {
    uint8Arr outgoing;
    outgoing.data = message;

    serialPub_->publish(outgoing);

    // Same bytes for the UDP path; udp_sender_node sends them to the
    // address in its own config, so only data matters here.
    udpPacket packet;
    packet.data = message;
    udpPub_->publish(packet);
}

// void HitechBindings::setAngleCB_(const SetHitechAngle::Request::SharedPtr
// req,
//                                  SetHitechAngle::Response::SharedPtr res) {
//     // get the data out of the request
//     int num_incoming_angles = req->hitech_angle.size;
//     res->positions.resize(num_incoming_angles);

//     for (int i = 0; i < num_incoming_angles; i++) {
//         int servo_id = req->hitech_angle.motor_id[i];
//         int target_angle = req->hitech_angle.motor_angle[i];
//         int target_turn = req->hitech_angle.motor_turn[i];
//         auto instruction =
//             doubleWriteBuilder(WriteTasks::NEW_POSITION,
//             WriteTasks::NEW_TURN,
//                                servo_id, target_angle, target_turn);
//         // res->angles
//         res->positions[i] = target_angle / 4096 * 90 + target_turn * 360;
//         publishSerialCommand(instruction);
//     }
//     res->success = true;
// }

void HitechBindings::setPositionCB_(
    const SetHitechPosition::Request::SharedPtr req,
    SetHitechPosition::Response::SharedPtr res) {
    int num_incoming_positions = req->hitech_position.size;
    res->positions.resize(num_incoming_positions);
    for (int i = 0; i < num_incoming_positions; i++) {
        int servo_id = req->hitech_position.motor_id[i];
        if (servoMap_.find(servo_id) != servoMap_.end()) {
            int position = req->hitech_position.motor_pos[i];
            bool lower_check =
                checkLowerLimit(position, servoMap_.at(servo_id).servoMin);
            bool upper_check =
                checkUpperLimit(position, servoMap_.at(servo_id).servoMax);
            if (!lower_check) {
                RCLCPP_WARN(this->get_logger(),
                            "PosSubCb: id: %d, position %d requested was out "
                            "of bounds LB: %d. Ignoring instruction",
                            servo_id, position, servoMap_.at(i).servoMin);
            } else if (!upper_check) {
                RCLCPP_WARN(this->get_logger(),
                            "PosSubCb: id: %d, position %d requested was out "
                            "of bounds UB: %d. Ignoring instruction",
                            servo_id, position, servoMap_.at(i).servoMax);
            } else {
                int angle = position % 16384;
                int turn = position / 16384;

                servoMap_.at(servo_id).goalTurn = turn;
                publishSerialCommand(doubleWriteBuilder(
                    WriteTasks::NEW_POSITION, WriteTasks::NEW_TURN, servo_id,
                    angle, turn));
            }
            res->positions[i] = position;
        } else {
            RCLCPP_ERROR(this->get_logger(),
                         "Servo ID: %x is not in instantiated list. Command "
                         "will be ignored",
                         servo_id);
        }
    }
    res->success = true;
}

void HitechBindings::setStreamCB_(
    const SetStreamRegisters::Request::SharedPtr req,
    SetStreamRegisters::Response::SharedPtr res) {
    // if(req->toggle != )
    for (auto& setting : req->stream_settings) {
        // 1. check if the id is in the cached list
        int incoming_id = setting.servo_id;
        if (servoMap_.find(incoming_id) != servoMap_.end()) {
            // 2. check the streaming time
            if (servoMap_.at(incoming_id).stream_time != setting.stream_time) {
                servoMap_.at(incoming_id).stream_time = setting.stream_time;
                setStreamTime(incoming_id, setting.stream_time);
            }
            // 3. check the toggle
            if (servoMap_.at(incoming_id).stream_time != setting.toggle) {
                servoMap_.at(incoming_id).stream_toggle = setting.toggle;
                toggleStreamMode(incoming_id, setting.toggle);
            }
            // 4. check the parameters
            /**
             * @note I have spent a while thinking about how to make this
             * clever, checking cached values and all that jazz. Then I realsied
             * we will call this once in a blue moon and I doubt the extra
             * computation will actually hurt us all that much.
             * In short, apologies if it is a bit long, but at least it'll
             * definitely be ligible.
             *
             */
            // 4.0 param 0
            switch (setting.addr_0.size()) {
                case 1:
                    servoMap_.at(incoming_id).stream_00 = setting.addr_0.at(0);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_0,
                                 setting.addr_0.at(0), 0x00);
                    break;
                case 2:
                    servoMap_.at(incoming_id).stream_00 = setting.addr_0.at(0);
                    servoMap_.at(incoming_id).stream_01 = setting.addr_0.at(1);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_0,
                                 setting.addr_0.at(0), setting.addr_0.at(1));
                    break;
                case 0:
                    RCLCPP_ERROR(this->get_logger(),
                                 "nothing set on addr_0 for id %d",
                                 incoming_id);
                    break;
                default:
                    RCLCPP_ERROR(this->get_logger(),
                                 "More than 2 streams for id %d "
                                 "registers were sent to addr_0. Ignoring.",
                                 incoming_id);
                    break;
            }
            // 4.1 param 1
            switch (setting.addr_1.size()) {
                case 1:
                    servoMap_.at(incoming_id).stream_10 = setting.addr_1.at(0);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_1,
                                 setting.addr_1.at(0), 0x00);
                    break;
                case 2:
                    servoMap_.at(incoming_id).stream_10 = setting.addr_1.at(0);
                    servoMap_.at(incoming_id).stream_11 = setting.addr_1.at(1);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_1,
                                 setting.addr_1.at(0), setting.addr_1.at(1));
                    break;
                case 0:
                    RCLCPP_ERROR(this->get_logger(),
                                 "nothing set on addr_1 for id %d",
                                 incoming_id);
                    break;
                default:
                    RCLCPP_ERROR(this->get_logger(),
                                 "More than 2 streams for id %d "
                                 "registers were sent to addr_1. Ignoring.",
                                 incoming_id);
                    break;
            }
            // 4.2 param 2
            switch (setting.addr_2.size()) {
                case 1:
                    servoMap_.at(incoming_id).stream_20 = setting.addr_2.at(0);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_2,
                                 setting.addr_2.at(0), 0x00);
                    break;
                case 2:
                    servoMap_.at(incoming_id).stream_20 = setting.addr_2.at(0);
                    servoMap_.at(incoming_id).stream_21 = setting.addr_2.at(1);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_2,
                                 setting.addr_2.at(0), setting.addr_2.at(1));
                    break;
                case 0:
                    RCLCPP_ERROR(this->get_logger(),
                                 "nothing set on addr_2 for id %d",
                                 incoming_id);
                    break;
                default:
                    RCLCPP_ERROR(this->get_logger(),
                                 "More than 2 streams for id %d "
                                 "registers were sent to addr_2. Ignoring.",
                                 incoming_id);
                    break;
            }
            // 4.3 param 3
            switch (setting.addr_3.size()) {
                case 1:
                    servoMap_.at(incoming_id).stream_30 = setting.addr_3.at(0);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_3,
                                 setting.addr_3.at(0), 0x00);
                    break;
                case 2:
                    servoMap_.at(incoming_id).stream_30 = setting.addr_3.at(0);
                    servoMap_.at(incoming_id).stream_31 = setting.addr_3.at(1);
                    setStreamReg(incoming_id, WriteTasks::REG_STREAM_3,
                                 setting.addr_3.at(0), setting.addr_3.at(1));
                    break;
                case 0:
                    RCLCPP_ERROR(this->get_logger(),
                                 "nothing set on addr_3 for id %d",
                                 incoming_id);
                    break;
                default:
                    RCLCPP_ERROR(this->get_logger(),
                                 "More than 2 streams for id %d "
                                 "registers were sent to addr_3. Ignoring.",
                                 incoming_id);
                    break;
            }
        }
    }
    res->success = true;
}

void HitechBindings::setStreamTime(uint8_t servo_id, int stream_time) {
    auto instruction =
        singleWriteBuilder(WriteTasks::STREAM_TIME, servo_id, stream_time);
    publishSerialCommand(instruction);
}

void HitechBindings::toggleStreamMode(uint8_t servo_id, bool toggle) {
    auto instruction =
        singleWriteBuilder(WriteTasks::STREAM_MODE, servo_id, toggle);
    publishSerialCommand(instruction);
}

void HitechBindings::setStreamReg(uint8_t servo_id, WriteTasks stream_addr,
                                  uint8_t reg1, uint8_t reg2) {
    uint16_t stream_reg_combined = reg1 | (reg2 << 8);
    auto instruction =
        singleWriteBuilder(stream_addr, servo_id, stream_reg_combined);
    publishSerialCommand(instruction);
}

WriteTasks HitechBindings::WriteTaskfromUint(uint8_t val) {
    switch (val) {
        case WriteTasks::NEW_POSITION:
            return WriteTasks::NEW_POSITION;
        case WriteTasks::NEW_TURN:
            return WriteTasks::NEW_TURN;
        case WriteTasks::SERVO_MAX:
            return WriteTasks::SERVO_MAX;
        case WriteTasks::SERVO_MIN:
            return WriteTasks::SERVO_MIN;
        case WriteTasks::SERVO_ZERO:
            return WriteTasks::SERVO_ZERO;
        case WriteTasks::NEW_SPEED:
            return WriteTasks::NEW_SPEED;
        case WriteTasks::STREAM_MODE:
            return WriteTasks::STREAM_MODE;
        case WriteTasks::STREAM_TIME:
            return WriteTasks::STREAM_TIME;
        case WriteTasks::REG_STREAM_0:
            return WriteTasks::REG_STREAM_0;
        case WriteTasks::REG_STREAM_1:
            return WriteTasks::REG_STREAM_1;
        case WriteTasks::REG_STREAM_2:
            return WriteTasks::REG_STREAM_2;
        case WriteTasks::REG_STREAM_3:
            return WriteTasks::REG_STREAM_3;

        default:
            return WriteTasks::ERROR;
    }
}

void HitechBindings::posSubCB_(const HitechPosition& msg) {
    int num_incoming_pos = msg.size;
    for (int i = 0; i < num_incoming_pos; i++) {
        int req_id = msg.motor_id[i];

        if (servoMap_.find(req_id) != servoMap_.end()) {
            // check for bounds
            bool lower_check = checkLowerLimit(msg.motor_pos.at(i),
                                               servoMap_.at(req_id).servoMin);
            bool upper_check = checkUpperLimit(msg.motor_pos.at(i),
                                               servoMap_.at(req_id).servoMax);
            if (!lower_check) {
                RCLCPP_WARN(this->get_logger(),
                            "PosSubCb: id: %d, position %d requested was out "
                            "of bounds LB: %d. Ignoring instruction",
                            req_id, msg.motor_pos[i], servoMap_.at(i).servoMin);
            } else if (!upper_check) {
                RCLCPP_WARN(this->get_logger(),
                            "PosSubCb: id: %d, position %d requested was out "
                            "of bounds UB: %d. Ignoring instruction",
                            req_id, msg.motor_pos[i], servoMap_.at(i).servoMax);
            } else {
                int angle = msg.motor_pos.at(i) % 16384;
                int turn = msg.motor_pos.at(i) / 16384;

                servoMap_.at(req_id).goalTurn = turn;
                publishSerialCommand(doubleWriteBuilder(
                    WriteTasks::NEW_POSITION, WriteTasks::NEW_TURN, req_id,
                    angle, turn));
            }
        }
    }
}

void HitechBindings::setTorqueLimitCB_(
    const SetLimitPWM::Request::SharedPtr req,
    SetLimitPWM::Response::SharedPtr res) {
    for (int i = 0; i < req->size; i++) {
        int req_id = req->motor_id.at(i);
        uint16_t pwm_in = req->pwm_limit.at(i);
        if (servoMap_.find(req_id) != servoMap_.end()) {
            setTorqueLimit(req_id, pwm_in);
        }
    }
    res->success = true;
}

void HitechBindings::setTorqueLimit(uint8_t servo_id, uint16_t limit) {
    publishSerialCommand(
        singleWriteBuilder(WriteTasks::TORQUE_LIMIT, servo_id, limit));
    servoMap_.at(servo_id).torqueMax = limit;
}

void HitechBindings::releaseEStopCB_(const ReleaseEStop::Request::SharedPtr req,
                                     ReleaseEStop::Response::SharedPtr res) {
    for (int i = 0; i < req->size; i++) {
        int req_id = req->servo_id.at(i);
        if (servoMap_.find(req_id) != servoMap_.end()) {
            publishSerialCommand(doubleWriteBuilder(
                WriteTasks::NEW_POSITION, WriteTasks::NEW_TURN, req_id,
                servoMap_[req_id].currPos, servoMap_[req_id].currTurn));
            servoMap_[req_id].stalling = false;
            publishSerialCommand(
                singleWriteBuilder(WriteTasks::REG_POWER_CONFIG, req_id, 0));
        }
    }
    res->success = true;
}
