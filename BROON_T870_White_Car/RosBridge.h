#pragma once

#include "BuildOptions.h"

#if BROON_ENABLE_ROS

#include <Arduino.h>
#include <stdio.h>
#include <avr/pgmspace.h>
#include <ros.h>
#include <erp42_msgs/DriveCmd.h>
#include <erp42_msgs/SerialFeedBack.h>

#include "BroonT870Core.h"
#include "ControllerConfig.h"

namespace BroonT870Controller {

// NodeHandle_ serializes TopicInfo into message_out after a seven-byte frame
// prefix and adds a trailing checksum. The two advertised topics require at
// most 97 payload bytes (/erp42_serial/feedback) and therefore 105 frame
// bytes. SerialFeedBack is 26 payload bytes (two AVR float64 encodings) or 34
// frame bytes; DriveCmd is seven input bytes. 192-byte buffers leave 87 bytes
// beyond the largest negotiated frame while avoiding the Uno default's 280 B
// input and output buffers. This bridge owns exactly one subscriber and one
// publisher, so allocating rosserial's default 25 slots per direction is not
// justified.
constexpr int kRosBridgeMaxSubscribers = 1;
constexpr int kRosBridgeMaxPublishers = 1;
constexpr int kRosBridgeTransportBufferBytes = 192;
constexpr int kRosBridgeLargestTopicInfoFrameBytes = 105;
constexpr int kRosBridgeSerialFeedbackFrameBytes = 34;

static_assert(kRosBridgeTransportBufferBytes >=
                  kRosBridgeLargestTopicInfoFrameBytes,
              "ROS transport buffer must fit TopicInfo negotiation");
static_assert(kRosBridgeTransportBufferBytes >=
                  kRosBridgeSerialFeedbackFrameBytes,
              "ROS transport buffer must fit SerialFeedBack");

using RosBridgeNodeHandle =
    ros::NodeHandle_<ArduinoHardware, kRosBridgeMaxSubscribers,
                     kRosBridgeMaxPublishers, kRosBridgeTransportBufferBytes,
                     kRosBridgeTransportBufferBytes>;

struct RosDriveReceipt {
  uint16_t kph;
  int16_t degrees;
  uint8_t brake;
  uint8_t gear;
  uint8_t estop;
  uint32_t receivedAtMs;
  bool received;
};

class RosBridge {
 public:
  RosBridge()
      : driveSubscriber_("/erp42_serial/drive", &RosBridge::onDriveCommand),
        feedbackPublisher_("/erp42_serial/feedback", &feedbackMessage_),
        receipt_{0U, 0, 0U, erp42_msgs::DriveCmd::GEAR_NEUTRAL, 0U,
                 0UL, false},
        aliveCounter_(0U) {}

  void begin() {
    activeBridge_ = this;
    node_.initNode();
    node_.subscribe(driveSubscriber_);
    node_.advertise(feedbackPublisher_);
  }

  void spinOnce() {
    node_.spinOnce();
  }

  BroonT870::VehicleCommand vehicleCommand(
      uint32_t nowMs, uint16_t timeoutMs, int16_t maximumAbsKph,
      int16_t minimumDegrees, int16_t maximumDegrees, int16_t leftAdc,
      int16_t centerAdc, int16_t rightAdc) const {
    BroonT870::VehicleCommand command = {0, 0, 0.0f, BroonT870::MODE_ROS,
                                         nowMs, false, false, false};
    if (!receipt_.received ||
        BroonT870::hasElapsed(nowMs, receipt_.receivedAtMs, timeoutMs)) {
      return command;
    }
    if (maximumAbsKph <= 0) {
      return command;
    }

    if (receipt_.gear != erp42_msgs::DriveCmd::GEAR_FORWARD &&
        receipt_.gear != erp42_msgs::DriveCmd::GEAR_NEUTRAL &&
        receipt_.gear != erp42_msgs::DriveCmd::GEAR_REVERSE) {
      return command;
    }
    const uint16_t limitedKph =
        receipt_.kph > static_cast<uint16_t>(maximumAbsKph)
            ? static_cast<uint16_t>(maximumAbsKph)
            : receipt_.kph;
    command.drivePwm = receipt_.gear == erp42_msgs::DriveCmd::GEAR_REVERSE
                           ? -1
                           : (receipt_.gear == erp42_msgs::DriveCmd::GEAR_FORWARD
                                  ? 1
                                  : 0);
    command.targetSpeedKph = command.drivePwm == 0
                                 ? 0.0f
                                 : static_cast<float>(limitedKph);
    command.steerTargetAdc = BroonT870::degreesToSteerAdc(
        receipt_.degrees, minimumDegrees, maximumDegrees, leftAdc, centerAdc,
        rightAdc);
    command.receivedAtMs = receipt_.receivedAtMs;
    command.valid = true;
    command.brakeRequested = receipt_.brake != 0U;
    command.emergencyStopRequested = receipt_.estop != 0U;
    return command;
  }

  void publishFeedback(const BroonT870::EncoderMeasurement& frontEncoder,
                        int16_t steeringAdc,
                        BroonT870::ControlMode controlMode,
                        int16_t appliedDrivePwm, bool emergencyStopActive,
                        bool stopRequested) {
    const BroonT870::FeedbackStatus status = BroonT870::nextFeedbackStatus(
        emergencyStopActive, stopRequested, aliveCounter_);
    aliveCounter_ = status.alive;
    feedbackMessage_.MorA =
        controlMode == BroonT870::MODE_ROS ? 1U : 0U;
    feedbackMessage_.EStop = status.estop;
    feedbackMessage_.Gear = erp42_msgs::SerialFeedBack::GEAR_NEUTRAL;
    if (appliedDrivePwm > 0) {
      feedbackMessage_.Gear = erp42_msgs::SerialFeedBack::GEAR_FORWARD;
    } else if (appliedDrivePwm < 0) {
      feedbackMessage_.Gear = erp42_msgs::SerialFeedBack::GEAR_REVERSE;
    }
    feedbackMessage_.speed = frontEncoder.speedMps;
    feedbackMessage_.steer = static_cast<float>(steeringAdc);
    feedbackMessage_.brake = status.brake;
    feedbackMessage_.encoder = frontEncoder.deltaCount;
    feedbackMessage_.alive = status.alive;
    feedbackPublisher_.publish(&feedbackMessage_);
  }

  // Report mode/state changes and refresh AUX every 500ms, even when HOLD.
  void publishSafetyStatus(uint8_t state, uint8_t fault, uint8_t lastStop,
                           bool neutral, const BroonT870::RcSnapshot& rc,
                           BroonT870::ControlMode mode, uint32_t nowMs) {
    if (state == lastLoggedState_ && fault == lastLoggedFault_ &&
        lastStop == lastLoggedStop_ && mode == lastLoggedMode_ &&
        !BroonT870::hasElapsed(nowMs, lastSafetyLogMs_, 500UL)) return;
    const bool auxRange = BroonT870::isRcPulseWithinCalibration(
        rc.auxPulseUs, kRcAuxCalibration);
    const char* selection = !rc.auxValid || !auxRange ? PSTR("INVALID") :
        (rc.auxPulseUs <= kAuxRosThresholdUs ? PSTR("ROS") :
         (rc.auxPulseUs >= kAuxRcThresholdUs ? PSTR("RC") : PSTR("HOLD")));
    char message[136];
    snprintf_P(message, sizeof(message),
        PSTR("fw=" BROON_FIRMWARE_ID " mode=%S state=%u fault=%u last_stop=%u neutral=%u rc_s=%u%c rc_t=%u%c aux=%u%c range=%u sel=%S"),
        mode == BroonT870::MODE_ROS ? PSTR("ROS") : PSTR("RC"),
        state, fault, lastStop, neutral ? 1U : 0U,
        rc.steerPulseUs, rc.steerValid ? 'V' : 'X',
        rc.throttlePulseUs, rc.throttleValid ? 'V' : 'X',
        rc.auxPulseUs, rc.auxValid ? 'V' : 'X', auxRange ? 1U : 0U, selection);
    node_.loginfo(message);
    lastLoggedState_ = state;
    lastLoggedFault_ = fault;
    lastLoggedStop_ = lastStop;
    lastLoggedMode_ = mode;
    lastSafetyLogMs_ = nowMs;
  }

 private:
  static void onDriveCommand(const erp42_msgs::DriveCmd& message) {
    if (activeBridge_ == 0) {
      return;
    }
    // The callback is receive-only: it does not map commands or touch pins.
    activeBridge_->receipt_.kph = message.KPH;
    activeBridge_->receipt_.degrees = message.Deg;
    activeBridge_->receipt_.brake = message.brake;
    activeBridge_->receipt_.gear = message.Gear;
    activeBridge_->receipt_.estop = message.EStop;
    activeBridge_->receipt_.receivedAtMs = millis();
    activeBridge_->receipt_.received = true;
  }

  uint32_t lastSafetyLogMs_ = 0UL;
  uint8_t lastLoggedMode_ = 255U;
  uint8_t lastLoggedState_ = 255U;
  uint8_t lastLoggedFault_ = 255U;
  uint8_t lastLoggedStop_ = 255U;
  RosBridgeNodeHandle node_;
  erp42_msgs::SerialFeedBack feedbackMessage_;
  ros::Subscriber<erp42_msgs::DriveCmd> driveSubscriber_;
  ros::Publisher feedbackPublisher_;
  RosDriveReceipt receipt_;
  uint8_t aliveCounter_;

  static RosBridge* activeBridge_;
};

RosBridge* RosBridge::activeBridge_ = 0;

}  // namespace BroonT870Controller

#endif  // BROON_ENABLE_ROS
