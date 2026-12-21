#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <udp_msgs/msg/udp_packet.hpp>

#include "hitec-can-servo-reg-public.h"
#include "prizm_interfaces/msg/hitech_angle.hpp"
#include "prizm_interfaces/msg/hitech_position.hpp"
#include "prizm_interfaces/msg/hitech_status.hpp"
#include "prizm_interfaces/srv/detail/set_hitech_position__struct.hpp"
#include "prizm_interfaces/srv/release_e_stop.hpp"
#include "prizm_interfaces/srv/set_hitech_angle.hpp"
#include "prizm_interfaces/srv/set_hitech_position.hpp"
#include "prizm_interfaces/srv/set_limit_pwm.hpp"
#include "prizm_interfaces/srv/set_stream_registers.hpp"
// typedef prizm_interfaces::msg

enum RunMode {
    MULTI_TURN = 0,           // multi quadrant mode
    SERVO_MODE = 1,           // one quadrant
    CONTINUOUS_ROTATION = 2,  // needs direction and output
    SPEED = 3  // Experimental. needs direction and autocalcs output
};

enum WriteTasks {
    NEW_POSITION = e_POSITION_NEW,
    NEW_TURN = e_TURN_NEW,
    SERVO_MAX = e_POSITION_MAX,
    SERVO_MIN = e_POSITION_MIN,
    SERVO_ZERO = e_POSITION_MID,
    NEW_SPEED = e_VELOCITY,
    STREAM_MODE = e_STREAM_MODE,  // 0=off, 1=on
    STREAM_TIME = e_STREAM_TIME,  // ms
    TORQUE_LIMIT = e_TORQUE_MAX,
    REG_STREAM_0 = e_STREAM_0,
    REG_STREAM_1 = e_STREAM_1,
    REG_STREAM_2 = e_STREAM_2,
    REG_STREAM_3 = e_STREAM_3,
    REG_POWER_CONFIG = e_POWER,
    ERROR = 0xFF
};

enum ReadTasks {
    POSITION = 0x0C,        // 4095 = 90deg
    TURN = e_TURN_COUNT,    // 1 = 360deg
    VOLTAGE = e_VOLTAGE,    // 100 = 1.0V
    TORQUE = e_TORQUE,      // PWM out. 4095 = 100%
    VELOCITY = e_VELOCITY,  // posdiff/100msec
    CURRENT = 0xF0,         // not a real address in the manual
    /**
     * @brief
     * Bit6:    Volt Very low
     * Bit7:    Over Volt Break
     * Bit8:    Pos Emg Min under
     * Bit9:    Pos Emg Max over
     * Bit10:   MCU Temp under
     * Bit11:   MCU Temp over
     * Bit13:   Voltage Under
     * Bit14:   Voltage Over
     */
    E_STOP = e_EMERGENCY_STOP
};

struct hitechData {
    uint8_t run_mode = SERVO_MODE;
    uint16_t currAngle = 0x00;  // Range 0 -> 360. 4096 = 90deg
    uint16_t currTurn = 0x00;   // 1 = 360deg
    uint32_t currPos = 0x00;    // currTurn * 360 + currAngle
    uint16_t goalAngle = 0x00;  // Range 0 -> 360. 4096 = 90deg
    uint16_t goalTurn = 0x00;   // 1 = 360deg
    uint16_t goalPos = 0x00;    // currTurn * 360 + currAngle
    uint16_t currVel = 0x00;
    uint16_t servoMin = 0;  // minimum total angle i.e. angle + turn * 360. hex.
    uint16_t servoMax = 720;   // max angle i.e. angle + turn * 360. hex.
    uint16_t servoZero = 360;  // zero angle i.e. angle + turn * 360. deg.
    uint16_t voltage = 0x00;   // 100 = 1.0V
    uint16_t torque = 0x00;    // PWM. 4095 = 100%
    uint16_t torqueMax = 0xFE;
    uint8_t stream_toggle = false;
    uint16_t stream_time = 0x00;  // Interval to set. 0 to 10000 ms, 10001 to
                                  // 11000 = (Value-10000) Hz
    uint8_t stream_00 = 0x00;
    uint8_t stream_01 = 0x00;
    uint8_t stream_10 = 0x00;
    uint8_t stream_11 = 0x00;
    uint8_t stream_20 = 0x00;
    uint8_t stream_21 = 0x00;
    uint8_t stream_30 = 0x00;
    uint8_t stream_31 = 0x00;

    uint16_t e_stop = 0x00;
    int16_t current = 0x00;
    bool stalling = false;
    int16_t current_limit = 3000;  // mA
};

typedef std::map<uint8_t, hitechData> hitechMap;
typedef std_msgs::msg::UInt8MultiArray uint8Arr;
typedef udp_msgs::msg::UdpPacket udpPacket;
typedef prizm_interfaces::msg::HitechAngle HitechAngle;
typedef prizm_interfaces::msg::HitechPosition HitechPosition;
typedef prizm_interfaces::msg::HitechStatus HitechStatus;
typedef prizm_interfaces::srv::SetHitechAngle SetHitechAngle;
typedef prizm_interfaces::srv::SetStreamRegisters SetStreamRegisters;
typedef prizm_interfaces::srv::SetHitechPosition SetHitechPosition;
typedef prizm_interfaces::srv::SetLimitPWM SetLimitPWM;
typedef prizm_interfaces::srv::ReleaseEStop ReleaseEStop;

class HitechBindings : public rclcpp::Node {
   private:
    // initialisers
    void initContainers();
    void initParameters();
    void initSubscribers();
    void initPublishers();
    void initServices();
    void torqueLimits();

    /**
     * @brief Publisher matched callback. The first time /serial_write or
     * udp_write gains a subscriber, sends the zero position and torque limit
     * frames. Publishing earlier (e.g. from the constructor) is lost because
     * DDS has not discovered the bridge yet.
     */
    void onWriteMatched_(rclcpp::MatchedInfo& info);
    bool startupSent_ = false;

    // setters
    /**
     * @brief Takes in parsed received data and populates the relevant structs
     * with the obtained info.
     *
     * @param servo_id servo id to update
     * @param addr register the data came from
     * @param data data repacked into a single int
     */
    void readHandler(uint8_t servo_id, uint8_t addr, int16_t data);

    /**
     * @brief Set the Stream Time for a servo and publish it downstream
     *
     * @param servo_id servo id to operate on
     * @param stream_time Interval to set. 0 to 10000 ms, 10001 to 11000 =
     * (Value-10000) Hz
     */
    void setStreamTime(uint8_t servo_id, int stream_time);

    /**
     * @brief Toggle the Stream Mode for a servo and publish downstream.
     *
     * @param servo_id servo id to operate on
     * @param toggle True: stream at frequency ```HitechData::stream_time```
     */
    void toggleStreamMode(uint8_t servo_id, bool toggle);

    /**
     * @brief Set a pair of streaming registers for a given servo id
     *
     * @param servo_id servo id to operate on
     * @param stream_addr See ```WriteTasks::REG_STREAM_0/1/2/3```.
     * @param reg1 First address to stream. See ```ReadTasks``` for valid inputs
     * @param reg2 Second address to stream. See ```ReadTasks``` for valid
     * inputs
     */
    void setStreamReg(uint8_t servo_id, WriteTasks stream_addr, uint8_t reg1,
                      uint8_t reg2);

    void setTorqueLimit(uint8_t servo_id, uint16_t limit);
    // getters

    // attributes
    uint8_t canProtocol_ = 0x01;  // make this configurable
    int numServos_, numMotors_;
    std::string paramNamespace_ = "hitech_driver";
    std::vector<int64_t> servoMins_, servoMaxs_, servoZeros_;
    std::vector<int64_t> speedMins_, speedMaxs_, torqueMaxs_, stallCurrents_;
    std::vector<int64_t> servoIds_, motorIds_;
    // bytes received from the Feather that don't yet form a complete frame
    std::vector<uint8_t> rxBuf_;
    static constexpr size_t RX_BUF_MAX = 256;
    // publishers
    // rclcpp::Publisher<HitechAngle>::SharedPtr anglePub_;
    rclcpp::Publisher<uint8Arr>::SharedPtr serialPub_;
    rclcpp::Publisher<udpPacket>::SharedPtr udpPub_;
    rclcpp::Publisher<HitechPosition>::SharedPtr positionPub_;
    rclcpp::Publisher<HitechStatus>::SharedPtr statusPub_;

    // subscribers
    rclcpp::Subscription<uint8Arr>::SharedPtr serialSub_;
    rclcpp::Subscription<udpPacket>::SharedPtr udpSub_;
    rclcpp::Subscription<HitechPosition>::SharedPtr hitechPosSub_;

    // services
    // rclcpp::Service<SetHitechAngle>::SharedPtr setAngleSrv_;
    rclcpp::Service<SetStreamRegisters>::SharedPtr setStreamSrv_;
    rclcpp::Service<SetHitechPosition>::SharedPtr setPositionSrv_;
    rclcpp::Service<SetLimitPWM>::SharedPtr setTorqueLimitSrv_;
    rclcpp::Service<ReleaseEStop>::SharedPtr releaseEStopSrv_;
    // clients

    // callbacks
    void serialReadCB_(const uint8Arr& msg);
    void udpReadCB_(const udpPacket& msg);
    // void setAngleCB_(const SetHitechAngle::Request::SharedPtr req,
    //                  SetHitechAngle::Response::SharedPtr res);
    void setStreamCB_(const SetStreamRegisters::Request::SharedPtr req,
                      SetStreamRegisters::Response::SharedPtr res);
    void setPositionCB_(const SetHitechPosition::Request::SharedPtr req,
                        SetHitechPosition::Response::SharedPtr res);
    void setTorqueLimitCB_(const SetLimitPWM::Request::SharedPtr req,
                           SetLimitPWM::Response::SharedPtr res);
    void releaseEStopCB_(const ReleaseEStop::Request::SharedPtr req,
                         ReleaseEStop::Response::SharedPtr res);
    void posSubCB_(const HitechPosition& msg);

   public:
    HitechBindings() : Node("HitechBindings") {}
    HitechBindings(std::string& nodeName, rclcpp::NodeOptions& options);
    ~HitechBindings();

    /**
     * @brief Send every servo to its configured zero. Must be called while the
     * rclcpp context is still valid (e.g. from a pre-shutdown callback), as
     * publishes after rclcpp::shutdown() are silently dropped.
     */
    void zeroServos();

    // helpers
    std::vector<uint8_t> singleWriteBuilder(WriteTasks task, int id,
                                            int target);
    std::vector<uint8_t> doubleWriteBuilder(WriteTasks task1, WriteTasks task2,
                                            int id, int target1, int target2);

    /**
     * @brief Extracts the servo id, register and data from a single read
     * instruction ('v'). Once that is done, it calls
     * ```HitechBindings::ReadHandler``` to update the relevant containers with
     * the incoming info.
     *
     * @param msg Uint8 array coming out of the serial_read/udp_read streams.
     */
    void singleReadHandler(const uint8Arr& msg);

    /**
     * @brief Extracts the servo id, register and data from a double read
     * instruction ('V'). Once that is done, it calls
     * ```HitechBindings::ReadHandler``` twice to update the relevant containers
     * with the incoming info.
     *
     * @param msg Uint8 array coming out of the serial_read/udp_read streams.
     */
    void doubleReadHandler(const uint8Arr& msg);

    /**
     * @brief Call this to validate if the incoming position (angle + turn *
     * 360) is within the upper limit defined at startup. See
     * ```HitechMap::servoMax```
     *
     * @param incoming_pos Incoming new position
     * @param upper_limit Upper limit for this specific servo
     * @return true Incoming is valid (i.e. less than upper limit)
     * @return false Incoming is not valid (i.e. greater than upper limit)
     */
    bool checkUpperLimit(uint16_t incoming_pos, uint16_t upper_limit) {
        return incoming_pos < upper_limit;
    }

    /**
     * @brief Call this to validate if the incoming position (angle + turn *
     * 360) is within the upper limit defined at startup. See
     * ```HitechMap::servoMin```
     *
     * @param incoming_pos Incoming new position
     * @param lower_limit Upper limit for this specific servo
     * @return true Incoming is valid (i.e. greater than lower limit)
     * @return false Incoming is not valid (i.e. less than than lower limit)
     */
    bool checkLowerLimit(uint16_t incoming_pos, uint16_t lower_limit) {
        return incoming_pos > lower_limit;
    }

    /**
     * @brief Takes in angle in degrees and returns it mapped to Hitech's weird
     * 4096/90 ratio of angle. If you are taking an unbounded (greater than 360)
     * angle into this make sure you also call
     * ```HitechBindings::degToTurnHex``` to get the required turns to match the
     * servo position expected.
     *
     * @param deg input angle in degrees.
     * @return int 0 .. 360 position mapped to the 4096/90 range.
     */
    int degToAngleHex(int deg) { return (float(deg % 360) / 90) * 4096; }

    /**
     * @brief Takes in angle in degrees and returns the number of turns needed
     * in multi-turn mode to achieve the position. Unless there is some edge
     * case I am not thinking of, you will always be calling this in conjunction
     * with ```HitechBindings::degToAngleHex```.
     *
     * @param deg input angle in degrees.
     * @return int number of turns needed.
     */
    int degToTurnHex(int deg) { return (deg / 360); }

    int degToPosHex(int deg) { return deg * 4096 / 90; }

    /**
     * @brief Feed raw bytes from the Feather (serial or UDP) into the frame
     * parser. Bytes are buffered until they form a complete 'V' (8-byte) or
     * 'v' (5-byte) frame for a known servo/motor id; anything else is skipped
     * one byte at a time to resync. Handles frames split across or packed
     * into one transport message.
     *
     * @param bytes raw bytes as received
     */
    void receiveBytes(const std::vector<uint8_t>& bytes);

    void publishServoInfo();
    void publishSerialCommand(std::vector<uint8_t> message);

    WriteTasks WriteTaskfromUint(uint8_t val);
    // structs
    hitechMap servoMap_, motorMap_;
};
