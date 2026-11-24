// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// ���̺귯��(���� ����) �ҷ�����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
#include <Arduino.h>          // �Ƶ��̳� �⺻ ��� (digitalWrite, analogWrite ��)
#include <util/atomic.h>      // ���ͷ�Ʈ �߿� �����͸� �����ϰ� �б� ���� ����

#include "BroonT870Core.h"    // BROON T870 ���� ���� �ٽ� ���� ����

#include "BuildOptions.h"     // "ROS �ѱ�/����", "��� ��� ����" ���� ���� ���� ����ġ
#include "ControllerConfig.h" // �� ��ȣ, �ӵ� �Ѱ谪 �� ��ü���� ��������
#include "RosBridge.h"        // ��ǻ��(ROS)�� ����ϴ� �ٸ� ����

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// using ����: "BroonT870::ControlMode" ���� �� �̸��� "ControlMode"�� ª�� ���� ���� ���
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
using BroonT870::ControlMode;           // ���� ��� Ÿ�� (RC �Ǵ� ROS)
using BroonT870::ControllerState;       // ��Ʈ�ѷ� ���� Ÿ�� (�������, Ȱ��, ���� ��)
using BroonT870::DrivePairResult;       // ��/�� ���� ���� ��� ��� Ÿ��
using BroonT870::DrivePairState;        // ��/�� ���� ���� ���� ���� Ÿ��
using BroonT870::EncoderMeasurement;   // ���ڴ� ������ Ÿ�� (�ӵ�, ȸ���� ��)
using BroonT870::FaultCode;            // ���� �ڵ� Ÿ��
using BroonT870::MotorOutputState;     // ���� ��� ���� Ÿ�� (����, PWM ��)
using BroonT870::RcSnapshot;           // RC ������ ��ȣ ������ Ÿ��
using BroonT870::SafetyInputs;         // ���� �Ǵܿ� �ʿ��� �Է°� ���� Ÿ��
using BroonT870::SafetyResult;         // ���� �Ǵ� ��� Ÿ��
using BroonT870::SafetyState;          // ���� �ý��� ���� ���� Ÿ��
using BroonT870::SpeedPiState;
using BroonT870::SteeringWatchdogState; // ���� ��ġ��(������) ���� ���� Ÿ��
using BroonT870::VehicleCommand;       // ���� ���� Ÿ�� (�ӵ�, ����, ��ȿ ���� ��)
using BroonT870::MODE_RC;              // RC ���� ��带 ��Ÿ���� ���
using BroonT870::MODE_ROS;             // ROS �������� ��带 ��Ÿ���� ���
using BroonT870::STATE_BOOT_LOCKED;    // ���� ���� ��� ���� ��� (��� ����)
using BroonT870::STATE_FAULT_LATCHED;  // ���� �߻� �� ��� ���� ���
using BroonT870::FAULT_CONFIGURATION;  // ������ ���� �ڵ� ���
using BroonT870::FAULT_NONE;           // ���� ������ ��Ÿ���� ���
using BroonT870::FAULT_STEERING_RUNTIME; // ���� �� ���� ���� �ڵ� ���
using BroonT870::FAULT_STEERING_SENSOR;  // ���� ���� ���� �ڵ� ���
using BroonT870::FAULT_STEERING_STALL;   // ���� ���� ���� ���� �ڵ� ���
using BroonT870::FAULT_DRIVE_NO_FEEDBACK;
using BroonT870::FAULT_DRIVE_OVERSPEED;

using BroonT870Controller::MotorPins;  // ���� �� ���� Ÿ�� (PWM�� + ������)

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// namespace {}: �� ���� ����/�Լ��� �� ���� �ȿ����� ��� ���� (�̸� �浹 ����)
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
namespace {

// �չ��� ���ڴ�(���� ȸ�� ����) �� ī��Ʈ ? volatile: ���ͷ�Ʈ�� ������ �ٲ� �� �־� �׻� �ֽŰ� �б�
volatile long frontEncoderCount = 0;
// ���� ���ڴ� ���°� (A��/B�� ����) ? ���� ���¿� ���� ȸ�� ���� �Ǵ�
volatile uint8_t previousFrontEncoderState = 0U;

BroonT870::BroonT870RcInput rcInput; // RC ������ ��ȣ�� ����/�Ľ��ϴ� ��ü
#if BROON_ENABLE_ROS                 // ROS ����� ���� ���� ���� ������
BroonT870Controller::RosBridge rosBridge; // ��ǻ��(ROS)�� ����ϴ� �긮�� ��ü
#endif
ControlMode selectedMode = MODE_RC;  // ���� ���õ� ���� ��� (�⺻��: RC ���)
VehicleCommand rcCommand  = {0, 0, 0.0f, MODE_RC,  0UL, false, false, false};
VehicleCommand rosCommand = {0, 0, 0.0f, MODE_ROS, 0UL, false, false, false};
VehicleCommand activeCommand = {0, 0, 0.0f, MODE_RC, 0UL, false, false, false};
SafetyState safetyState   = {STATE_BOOT_LOCKED, FAULT_NONE, 0UL, false}; // ���� �ý��� ���� ���� (���� ������� ����)
SafetyResult safetyResult = {STATE_BOOT_LOCKED, FAULT_NONE, false, true}; // ���� �Ǵ� ��� (��� ������ ����)
DrivePairState drivePairState;                                  // ��/�� ���� ���� ���� ���� (���� ��ȯ Ÿ�̹� ���� ��)
MotorOutputState frontMotorOutputState    = {false};            // �� ���� ���� ���� ��� ����
MotorOutputState rearMotorOutputState     = {false};            // �� ���� ���� ���� ��� ����
MotorOutputState steeringMotorOutputState = {false};            // ����(�ڵ�) ���� ���� ��� ����
EncoderMeasurement frontEncoderMeasurement = {0, 0, 0.0f, 0.0f, false}; // �չ��� ���ڴ� ������ {��ȭī��Ʈ, ��ī��Ʈ, RPM, �ӵ�m/s, ������?}
SpeedPiState rosSpeedPiState = {0.0f, 0.0f};
BroonT870::DriveFeedbackWatchdogState driveFeedbackWatchdogState = {0UL,
                                                                    false};
RcSnapshot latestRcSnapshot = {0U, 0U, 0U, false, false, false}; // ���� �ֱ� RC ���� �޽��� ��ȿ��

bool outputHardwareInitialized = false; // ���� �� �ʱ�ȭ�� �Ϸ�ƴ��� ����
bool outputsAllowed = false;            // ���� ���� ����� ���� �������� ����
bool configurationValid = false;        // ������(Ķ���극�̼� ��)�� ��� ��ȿ���� ����
BroonT870::SteeringAdcGuardState steeringAdcGuard = {0UL, false, false, false};
bool steeringAdcInhibited = false;
bool steeringSensorFault = false;       // ���� ���� ���� �߻� ����
bool steeringStallFault = false;        // ���� ���� ����(����) ���� �߻� ����
bool steeringRuntimeFault = false;      // ���� ���� �� ���� �߻� ����
bool driveNoFeedbackFault = false;
bool driveOverspeedFault = false;
// Bit mask of the most recent stop input: 1 throttle invalid, 2 steer
// invalid (RC only), 4 AUX invalid, 8 throttle-cut, 16 command invalid,
// 32 brake request. Retained during neutral wait so the trigger is visible.
uint8_t lastStopReason = 0U;
bool latestThrottleNeutral = false;
bool rcStopActive = true;               // ������ ����Ʋ ��ȣ �ս� ���� ����(�ʱⰪ: ����)
bool rcThrottleSeen = false;
bool lastRcThrottleWasStop = true;
bool rcDriveSignalHeld = false;
bool rcSteeringInitialized = false;
uint32_t lastValidRcThrottleMs = 0UL;
int16_t rosSpeedControlPwm = 0;
int8_t rosAppliedGearDirection = 0;
uint8_t rosGearStoppedSamples = 0U;
bool hillHoldWasRequested = false;
int16_t latestDriveRequestedPwm = 0;
int16_t latestFrontDrivePwm = 0;
int16_t latestRearDrivePwm = 0;
int16_t latestSteeringGuardedPwm = 0;
int16_t latestSteeringAuthorizedPwm = 0;
float measuredAbsoluteKph = 0.0f;
int16_t latestSteeringAdc = 0;          // ���� ���� �ֽ� ADC�� (0~1023, ���� �ڵ� ����)
int16_t minimumSeenSteeringAdc = 1023;  // ���� �� ������ ���� ADC �ּڰ�
int16_t maximumSeenSteeringAdc = 0;     // ���� �� ������ ���� ADC �ִ�
SteeringWatchdogState steeringWatchdogState = {false, 0, 0UL, 0UL, 0}; // ���� ��ġ�� ���� ����
BroonT870::SteeringStabilizerState steeringStabilizerState =
    BroonT870::initialSteeringStabilizerState();
uint32_t lastControlMs = 0UL;           // ���������� ���� �ֱ� ó���� ������ �ð�(ms)
uint32_t lastEncoderSampleMs = 0UL;    // ���������� ���ڴ��� ���ø��� �ð�(ms)
uint32_t lastStatusMs = 0UL;           // ���������� ���¸� ����� �ð�(ms)
uint32_t latestRcReadUs = 0UL;         // A0/A1/A2 pulseIn 3ä���� �д� �� �ɸ� �ð�
bool controlClockStarted = false;       // ���� �ֱ� Ÿ�̸Ӱ� ���۵ƴ��� ����
bool controlTickDue = false;            // �̹� �������� ���� ó���� �ؾ� �ϴ��� ����
bool encoderClockStarted = false;       // ���ڴ� ���ø� Ÿ�̸Ӱ� ���۵ƴ��� ����
uint32_t latestEncoderSampleTimeMs = 0UL;
bool statusClockStarted = false;        // ���� ��� Ÿ�̸Ӱ� ���۵ƴ��� ����

void resetRosSpeedControl();

// Reject a one-sample potentiometer spike without adding time-domain lag.
int16_t readSteeringAdcMedian3() {
  const int16_t a = analogRead(BroonT870Controller::kSteeringSensorPin);
  const int16_t b = analogRead(BroonT870Controller::kSteeringSensorPin);
  const int16_t c = analogRead(BroonT870Controller::kSteeringSensorPin);
  int16_t instantMedian = 0;
  if (a > b) {
    instantMedian = b > c ? b : (a > c ? c : a);
  } else {
    instantMedian = a > c ? a : (b > c ? c : b);
  }

  static bool initialized = false;
  static int16_t history[3] = {0, 0, 0};
  static uint8_t nextIndex = 0U;
  if (!initialized) {
    history[0] = history[1] = history[2] = instantMedian;
    initialized = true;
  } else {
    history[nextIndex] = instantMedian;
    nextIndex = static_cast<uint8_t>((nextIndex + 1U) % 3U);
  }

  const int16_t x = history[0];
  const int16_t y = history[1];
  const int16_t z = history[2];
  if (x > y) {
    if (y > z) return y;
    return x > z ? z : x;
  }
  if (x > z) return x;
  return y > z ? z : y;
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���� Ķ���극�̼�(������)�� ���������� ��ȿ���� Ȯ��
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
bool isValidSteeringCalibration() {
  const BroonT870Controller::SteeringCalibration& calibration =
      BroonT870Controller::kSteeringCalibration; // ���� ���Ͽ� ����� ���� ������ ��������
  return BroonT870::isSteeringCalibrationValid(
      calibration.leftMechanicalAdc,  // ���� ����� �Ѱ�(���� �ִ�) ADC��
      calibration.leftSafeAdc,        // ���� ���� �Ѱ� ADC��
      calibration.centerAdc,          // ���߾� ADC��
      calibration.rightSafeAdc,       // ������ ���� �Ѱ� ADC��
      calibration.rightMechanicalAdc, // ������ ����� �Ѱ�(���� �ִ�) ADC��
      calibration.adcIncreasesRight); // ADC���� ���������� ������ Ŀ������ ���� ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ��� �������� �ùٸ��� ���� ���� ? �ϳ��� false�� ���� ������� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
bool validateConfiguration() {
  return BROON_STEERING_CALIBRATION_CONFIRMED &&         // ���� ���� Ȯ�� �÷��װ� �����ƴ���
         BroonT870::isRcChannelCalibrationValid(
             BroonT870Controller::kRcSteerCalibration) && // RC ���� ä�� �������� �ùٸ���
         BroonT870::isRcThrottleConfigurationValid(
             BroonT870Controller::kRcThrottleCalibration,
             BroonT870Controller::kRcThrottleDeadbandUs) && // RC ����Ʋ �������� �����尡 �ùٸ���
         BroonT870::isAuxModeConfigurationValid(
             BroonT870Controller::kRcAuxCalibration,
             BroonT870Controller::kAuxRosThresholdUs,
             BroonT870Controller::kAuxRcThresholdUs) && // RC AUX ä��(��� ��ȯ ����) ������ �ùٸ���
         BroonT870Controller::countsPerWheelRev > 0.0f && // ���� �� ������ ���ڴ� ī��Ʈ�� �������
         BroonT870Controller::wheelCircumferenceM > 0.0f && // ���� �ѷ��� �������
         isValidSteeringCalibration() &&                  // ���� Ķ���극�̼��� ��ȿ����
         BroonT870Controller::kSteeringMaximumPwm > 0U && // ���� �ִ� PWM�� �������
         BroonT870Controller::kSteeringFullPwmErrorPermille > 0U &&
         BroonT870Controller::kSteeringFullPwmErrorPermille <= 1000U &&
         BroonT870Controller::kSteeringRestartConfirmSamples > 0U &&
         BroonT870Controller::kSteeringEndpointSettleErrorAdc <
             BroonT870Controller::kSteeringEndpointRestartErrorAdc &&
         BroonT870Controller::kDriveForwardMaxPwm > 0U && // ���� �ִ� PWM�� �������
         BroonT870Controller::kDriveReverseMaxPwm > 0U;   // ���� �ִ� PWM�� �������
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: �չ��� ���ڴ� A��B �� ���� ���� HIGH/LOW ���¸� �о� 0~3 ���ڷ� ��ȯ
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
uint8_t readFrontEncoderState() {
  return (digitalRead(BroonT870Controller::kFrontEncoderAPin) == HIGH ? 1U  // A���� HIGH�� ��Ʈ0=1
                                                                        : 0U) |
         (digitalRead(BroonT870Controller::kFrontEncoderBPin) == HIGH ? 2U  // B���� HIGH�� ��Ʈ1=1
                                                                        : 0U);
  // ���: A=LOW,B=LOW �� 0 / A=HIGH,B=LOW �� 1 / A=LOW,B=HIGH �� 2 / A=HIGH,B=HIGH �� 3
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���� ���ڴ� ���¿� ���� ���¸� ���� ī��Ʈ�� +1 �Ǵ� -1 ������Ʈ
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateFrontEncoderCount() {
  const uint8_t currentState = readFrontEncoderState(); // ���� ���ڴ� �� ���� �б�
  frontEncoderCount +=
      BroonT870::quadratureStep(previousFrontEncoderState, currentState); // ���������� ���̷� +1/-1/0 ����
  previousFrontEncoderState = currentState; // ���� ���¸� ���� �񱳸� ���� ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// ISR (���ͷ�Ʈ ���� ��ƾ): ���ڴ� A�� ��ȣ�� �ٲ�� ���� �ڵ� ȣ��
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void frontEncoderAIsr() {
  updateFrontEncoderCount(); // ī��Ʈ ������Ʈ
}

// ISR: ���ڴ� B�� ��ȣ�� �ٲ�� ���� �ڵ� ȣ��
void frontEncoderBIsr() {
  updateFrontEncoderCount(); // ī��Ʈ ������Ʈ
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���ͷ�Ʈ�� ���ع��� �ʰ� ���ڴ� ī��Ʈ�� �����ϰ� �о� ��ȯ
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
long atomicFrontEncoderCount() {
  long result;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { // �� ���� �ȿ����� ���ͷ�Ʈ�� �߻����� ���� (�����ϰ� �б�)
    result = frontEncoderCount;       // ���ڴ� ī��Ʈ �б�
  }
  return result; // ���� �� ��ȯ
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ������ ���� �ɿ� ����� PWM ��ȣ�� ���
//   pins          : �ش� ������ PWM�� + ������ ����
//   outputState   : �� ������ ���� ��� ���� (���� ��ȭ ������)
//   logicalPwm    : ��û PWM�� (���=����, ����=����, 0=����)
//   invertDirection: ���Ͱ� �ݴ�� ������� �� ���� ���� �÷���
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void writeMotor(const MotorPins& pins, MotorOutputState& outputState,
                int16_t logicalPwm,
                bool invertDirection) {
  const bool authorized = outputHardwareInitialized &&     // �ϵ���� �ʱ�ȭ �Ϸ�?
                          BROON_ENABLE_ACTUATOR_OUTPUTS && // ���� �������� ��� ���?
                          outputsAllowed;                  // ���� �ý��ۿ��� ��� ���?
  const BroonT870::MotorOutputPlan plan = BroonT870::planMotorOutput(
      outputState, logicalPwm, invertDirection, authorized); // ���� ����� ���⡤PWM ��ȹ ����
  analogWrite(pins.pwm, 0);         // �ϴ� PWM�� 0���� �ʱ�ȭ (�۸�ġ ����)
  if (plan.pwm == 0U) {
    return;                         // ��°��� 0�̸� ���⼭ ���� (���� ���� ����)
  }
  if (plan.directionWriteRequired) {                              // ���� ���� �ٲ�� �ϸ�
    digitalWrite(pins.dir, plan.directionHigh ? HIGH : LOW);     // ���� �ɿ� HIGH/LOW ���
  }
  analogWrite(pins.pwm, plan.pwm);  // ���� PWM ���� �ӵ� �ɿ� ���
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ��� ��Ȳ �� ��� ����(�ձ���/�ڱ���/����)�� ��� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void forceAllOutputsOff() {
  analogWrite(BroonT870Controller::kFrontDrivePins.pwm, 0); // �� ���� ���� PWM �� 0 (����)
  analogWrite(BroonT870Controller::kRearDrivePins.pwm, 0);  // �� ���� ���� PWM �� 0 (����)
  analogWrite(BroonT870Controller::kSteeringPins.pwm, 0);   // ���� ���� PWM �� 0 (����)
  latestSteeringGuardedPwm = 0;
  latestSteeringAuthorizedPwm = 0;
  BroonT870::resetSteeringStabilizer(steeringStabilizerState);
  latestFrontDrivePwm = 0;
  latestRearDrivePwm = 0;
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���� ������ ����ϰ� �ý����� ��� ���·� ��ȯ (����� ������ ���� �Ұ�)
//   fault : �߻��� ���� �ڵ�
//   nowMs : ���� �ð�(ms)
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void latchControllerFault(FaultCode fault, uint32_t nowMs) {
  if (safetyState.latchedFault == FAULT_NONE) {
    safetyState.latchedFault = fault; // ù ��° ������ ��� (���� ������ ����� ����)
  }
  safetyState.state = STATE_FAULT_LATCHED; // ���¸� "���� ���"���� ����
  outputsAllowed = false;                  // ��� ���� ��� ��� ����
  BroonT870::resetSteeringWatchdog(steeringWatchdogState,
                                   latestSteeringAdc, nowMs); // ���� ��ġ�� �ʱ�ȭ
  BroonT870::resetSpeedPi(rosSpeedPiState);
  BroonT870::resetDriveFeedbackWatchdog(driveFeedbackWatchdogState);
  rosSpeedControlPwm = 0;
  forceAllOutputsOff();                    // ��� ���� ��� ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ������ ���� �ֱⰡ �ƴ��� Ȯ�� ? true ��ȯ �� �̹� �ֱ⿡ ���� ó�� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
bool controlPeriodDue(uint32_t nowMs) {
  if (!controlClockStarted ||                       // Ÿ�̸Ӱ� ���� ���� �� �ưų�
      BroonT870::hasElapsed(nowMs, lastControlMs,
                            BroonT870Controller::kControlIntervalMs)) { // ���� �ֱ�(ms)�� ���������
    lastControlMs = nowMs;      // ������ ó�� �ð��� ����� ������Ʈ
    controlClockStarted = true; // Ÿ�̸� ���۵� ǥ��
    return true;                // "�̹� �ֱ� ó���� �ð��̴�!"
  }
  return false; // "���� �ֱⰡ �� �ƴ�"
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ��� ���� ���� OUTPUT���� �����ϰ� �ʱⰪ(0) ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void configureMotorPins() {
  pinMode(BroonT870Controller::kFrontDrivePins.pwm, OUTPUT); // �� ���� ���� �ӵ�(PWM) �� �� ��� ���
  pinMode(BroonT870Controller::kRearDrivePins.pwm,  OUTPUT); // �� ���� ���� �ӵ�(PWM) �� �� ��� ���
  pinMode(BroonT870Controller::kSteeringPins.pwm,   OUTPUT); // ���� ���� �ӵ�(PWM) �� �� ��� ���
  forceAllOutputsOff();                                      // �ʱ�ȭ ���� ��� ���͸� 0���� �����ϰ� ����

  pinMode(BroonT870Controller::kFrontDrivePins.dir, OUTPUT); // �� ���� ���� ���� �� �� ��� ���
  pinMode(BroonT870Controller::kRearDrivePins.dir,  OUTPUT); // �� ���� ���� ���� �� �� ��� ���
  pinMode(BroonT870Controller::kSteeringPins.dir,   OUTPUT); // ���� ���� ���� �� �� ��� ���
  digitalWrite(BroonT870Controller::kFrontDrivePins.dir, LOW); // �� ���� ���� �� �ʱⰪ LOW
  digitalWrite(BroonT870Controller::kRearDrivePins.dir,  LOW); // �� ���� ���� �� �ʱⰪ LOW
  digitalWrite(BroonT870Controller::kSteeringPins.dir,   LOW); // ���� ���� �� �ʱⰪ LOW
  frontMotorOutputState.directionHigh    = false; // �� ���� ���� ���� �ʱ�ȭ (LOW)
  rearMotorOutputState.directionHigh     = false; // �� ���� ���� ���� �ʱ�ȭ (LOW)
  steeringMotorOutputState.directionHigh = false; // ���� ���� ���� ���� �ʱ�ȭ (LOW)
  outputHardwareInitialized = true;               // �ϵ���� �ʱ�ȭ �Ϸ� ǥ��
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ��ǻ��(ROS)���� �ֽ� ���� ������ �޾� rosCommand�� ������Ʈ
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateRosCommand(uint32_t nowMs) {
#if BROON_ENABLE_ROS // ROS ����� ���� ��쿡�� �� �ڵ� ����
  rosCommand = rosBridge.vehicleCommand(
      nowMs,                                             // ���� �ð�(ms)
      BroonT870Controller::kRosTimeoutMs,               // ROS ���� ��ȿ �ð� ? �̺��� ���������� ����
      BroonT870Controller::kRosMaximumForwardKph,       // ROS ���� �ִ� �ӵ�(km/h)
      BroonT870Controller::kRosMinimumDegrees,          // ROS ���� �ּ� ����
      BroonT870Controller::kRosMaximumDegrees,          // ROS ���� �ִ� ����
      BroonT870Controller::kSteeringCalibration.leftSafeAdc,  // ���� ���� ADC��
      BroonT870Controller::kSteeringCalibration.centerAdc,    // �߾� ADC��
      BroonT870Controller::kSteeringCalibration.rightSafeAdc); // ������ ���� ADC��
#else
  (void)nowMs; // ROS ���������� �ƹ��͵� �� �� (nowMs �̻�� ��� ����)
#endif
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: RC ������ ��ȣ�� �а�, ��� ��ȯ �� ���� ���� ����(activeCommand)�� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateInputCommands(uint32_t nowMs, uint32_t nowUs) {
  const uint32_t rcReadStartedUs = micros();
  latestRcSnapshot =
      rcInput.snapshot(nowUs, BroonT870Controller::kRcTimeoutMs); // RC ���ű� ��ȣ�� ���ð� �������� �б�
  latestRcReadUs = micros() - rcReadStartedUs;
  const RcSnapshot& snapshot = latestRcSnapshot;
  if (snapshot.throttleValid) {
    rcThrottleSeen = true;
    lastValidRcThrottleMs = nowMs;
    lastRcThrottleWasStop = snapshot.throttlePulseUs <
        BroonT870Controller::kRcStopThresholdUs;
  }
  rcDriveSignalHeld = !snapshot.throttleValid &&
      BroonT870::shouldHoldRcDriveCommand(
          rcThrottleSeen, lastRcThrottleWasStop, nowMs,
          lastValidRcThrottleMs,
          BroonT870Controller::kRcDriveSignalGraceMs);
  rcStopActive = !snapshot.throttleValid && !rcDriveSignalHeld;
  const bool auxValid =
      snapshot.auxValid && BroonT870::isRcPulseWithinCalibration(
                               snapshot.auxPulseUs,
                               BroonT870Controller::kRcAuxCalibration); // AUX ä�� ��ȣ�� ��ȿ�ϰ� ���� ���� ������
  if (auxValid) {
    selectedMode = BroonT870::updateModeFromAux(
        selectedMode, snapshot.auxPulseUs,
        BroonT870Controller::kAuxRosThresholdUs,  // �� �� ���ϸ� ROS ���� ��ȯ
        BroonT870Controller::kAuxRcThresholdUs);  // �� �� �̻��̸� RC ���� ��ȯ
  }

  if (snapshot.steerValid) {
    uint16_t steerPulseUs = snapshot.steerPulseUs;
    const int16_t steerCenterErrorUs =
        static_cast<int16_t>(steerPulseUs) -
        static_cast<int16_t>(BroonT870Controller::kRcSteerCalibration.centerUs);
    if (abs(steerCenterErrorUs) <=
        static_cast<int16_t>(BroonT870Controller::kRcSteerDeadbandUs)) {
      steerPulseUs = BroonT870Controller::kRcSteerCalibration.centerUs;
    }
    rcCommand.steerTargetAdc = BroonT870::rcSteerToTargetAdc(
        steerPulseUs,
        BroonT870Controller::kRcSteerCalibration.minimumUs,
        BroonT870Controller::kRcSteerCalibration.centerUs,
        BroonT870Controller::kRcSteerCalibration.maximumUs,
        BroonT870Controller::kSteeringCalibration.leftSafeAdc,
        BroonT870Controller::kSteeringCalibration.centerAdc,
        BroonT870Controller::kSteeringCalibration.rightSafeAdc);
    rcSteeringInitialized = true;
  } else if (!rcSteeringInitialized) {
    rcCommand.steerTargetAdc =
        BroonT870Controller::kSteeringCalibration.centerAdc;
  }

  const bool freshThrottleCanDrive =
      snapshot.throttleValid && !lastRcThrottleWasStop;
  if (freshThrottleCanDrive) {
    rcCommand.drivePwm = BroonT870::rcThrottleToSignedPwm(
        snapshot.throttlePulseUs,                              // RC ����Ʋ ��ȣ �޽���(��s)
        BroonT870Controller::kRcThrottleCalibration.minimumUs, // ����Ʋ �ּڰ�(��s)
        BroonT870Controller::kRcThrottleCalibration.centerUs,  // ����Ʋ �߸���(��s)
        BroonT870Controller::kRcThrottleCalibration.maximumUs, // ����Ʋ �ִ�(��s)
        BroonT870Controller::kRcThrottleDeadbandUs,            // �߸� �ֺ� ������(��s)
        BroonT870Controller::kRcDriveForwardMaxPwm,            // RC ���� �ִ� PWM
        BroonT870Controller::kRcDriveReverseMaxPwm);           // RC ���� �ִ� PWM �� ��ȣ �ִ� PWM�� ��ȯ
    rcCommand.targetSpeedKph = 0.0f;
    rcCommand.receivedAtMs = nowMs;   // ���� ���� �ð� ���
    rcCommand.valid = true;           // RC ���� ��ȿ ǥ��
    rcCommand.brakeRequested = false; // �극��ũ ��û ����
    rcCommand.emergencyStopRequested = false;
  } else if (snapshot.throttleValid) {
    rcCommand.drivePwm = 0;
    rcCommand.targetSpeedKph = 0.0f;
    rcCommand.receivedAtMs = nowMs;
    rcCommand.valid = true;
    rcCommand.brakeRequested = false;
    rcCommand.emergencyStopRequested = false;
  } else if (!rcDriveSignalHeld) {
    rcCommand.drivePwm = 0;
    rcCommand.targetSpeedKph = 0.0f;
    rcCommand.receivedAtMs = nowMs;
    rcCommand.valid = false;
    rcCommand.brakeRequested = false;
    rcCommand.emergencyStopRequested = false;
  }

  activeCommand = BroonT870::selectActiveCommand(rcCommand, rosCommand,
                                                   selectedMode,
                                                   true); // AUX ���� ��ȿ�� ���� ��带 ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���� �ý��� ���¸� ������Ʈ�ϰ� ��� ��� ���θ� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateSteeringSensor(uint32_t nowMs) {
  latestSteeringAdc = readSteeringAdcMedian3();
  if (latestSteeringAdc < minimumSeenSteeringAdc)
    minimumSeenSteeringAdc = latestSteeringAdc;
  if (latestSteeringAdc > maximumSeenSteeringAdc)
    maximumSeenSteeringAdc = latestSteeringAdc;
  const BroonT870::SteeringAdcGuardResult result =
      BroonT870::updateSteeringAdcGuard(steeringAdcGuard, latestSteeringAdc,
          BroonT870Controller::kSteeringElectricalMinAdc,
          BroonT870Controller::kSteeringElectricalMaxAdc,
          BroonT870Controller::kSteeringAdcFaultConfirmMs,
          BroonT870Controller::kSteeringAdcHealthyHoldMs, nowMs);
  steeringAdcInhibited = result.inhibit;
  // ADC rail values are steering-only diagnostics. They never disarm drive.
  steeringSensorFault = result.fault;
}

void updateSafety(uint32_t nowMs) {
  controlTickDue = controlPeriodDue(nowMs); // ���� �ֱⰡ �ƴ��� Ȯ��
  if (!controlTickDue) {
    return; // �ֱⰡ �ƴϸ� �ƹ��͵� �� ��
  }

  updateSteeringSensor(nowMs);
  const bool hillEStopRequested = selectedMode == MODE_ROS && activeCommand.valid &&
      !activeCommand.brakeRequested && activeCommand.emergencyStopRequested &&
      activeCommand.targetSpeedKph == 0.0f &&
      BroonT870::signOf(activeCommand.drivePwm) > 0;
  const bool throttleNeutral = activeCommand.valid &&
      (selectedMode == MODE_ROS
           ? activeCommand.targetSpeedKph <= 0.0f
           : BroonT870::signOf(activeCommand.drivePwm) == 0);
  latestThrottleNeutral = throttleNeutral;
  uint8_t stopReason = 0U;
  if (!latestRcSnapshot.throttleValid) stopReason |= 1U;
  if (selectedMode == MODE_RC && !latestRcSnapshot.steerValid) stopReason |= 2U;
  if (!latestRcSnapshot.auxValid ||
      !BroonT870::isRcPulseWithinCalibration(latestRcSnapshot.auxPulseUs,
          BroonT870Controller::kRcAuxCalibration)) stopReason |= 4U;
  if (latestRcSnapshot.throttleValid && latestRcSnapshot.throttlePulseUs <
      BroonT870Controller::kRcStopThresholdUs) stopReason |= 8U;
  if (!activeCommand.valid) stopReason |= 16U;
  if (activeCommand.brakeRequested) stopReason |= 32U;
  if (steeringAdcInhibited) stopReason |= 64U;
  if (activeCommand.emergencyStopRequested) stopReason |= 128U;
  if (stopReason != 0U) lastStopReason = stopReason;
  const SafetyInputs inputs = {
      BROON_ENABLE_ACTUATOR_OUTPUTS != 0,         // ���� �������� ��� ���?
      BROON_STEERING_CALIBRATION_CONFIRMED != 0,  // ���� ���� Ȯ�ε�?
      configurationValid,                         // ������ ��ü ��ȿ?
      selectedMode == MODE_RC && rcStopActive,   // RC ��忡���� ������ ������ ����
      activeCommand.valid,                          // ADC�� ���� �㰡�� �и�
      activeCommand.brakeRequested ||
          (activeCommand.emergencyStopRequested && !hillEStopRequested),
      throttleNeutral,                            // ����Ʋ�� �߸�?
      false,                                      // ���� ADC�� ���⸸ ����
      false,                                      // ���� ������ ������ �������� ����
      false,                                      // ���� ������ ������ �������� ����
      driveNoFeedbackFault,                       // ���� ���� �� ���ڴ� ������?
      driveOverspeedFault,                        // ���� �ӵ� ����?
      selectedMode,                               // ���� ���õ� ���(RC/ROS)
      BroonT870Controller::kNeutralHoldMs,        // ��� �� �߸� ���� �ð� ����
  };
  safetyResult = BroonT870::updateSafetyState(safetyState, inputs, nowMs); // ��� �Է��� ������ ���� �Ǵ�
  outputsAllowed = safetyResult.outputsAllowed; // �Ǵ� ����� ���� ��� ��� ���� ������Ʈ
  if (safetyResult.immediateStop || !outputsAllowed) { // ��� ���� �����̰ų� ��� ������
    if (safetyResult.state == STATE_FAULT_LATCHED) resetRosSpeedControl();
    forceAllOutputsOff(); // ��� ���� ��� ����
  }
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ����(�ڵ�) ���͸� ��ǥ ������ ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateSteering(uint32_t nowMs) {
  if (!controlTickDue) {
    return; // ���� �ֱⰡ �ƴϸ� �ƹ��͵� �� ��
  }

  // Sensor sampling and inhibition run in updateSafety, before any output.
  if (steeringAdcInhibited) {
    latestSteeringGuardedPwm = 0;
    latestSteeringAuthorizedPwm = 0;
    writeMotor(BroonT870Controller::kSteeringPins,
               steeringMotorOutputState, 0,
               BroonT870Controller::kSteeringDirectionInverted);
    return;
  }

  const bool leftEndpointTarget =
      abs(static_cast<int>(activeCommand.steerTargetAdc) -
          BroonT870Controller::kSteeringCalibration.leftSafeAdc) <=
          BroonT870Controller::kSteeringLeftEndpointTargetBandAdc;
  const int16_t rawRequestedPwm = BroonT870::computeNormalizedSteeringPwm(
      activeCommand.steerTargetAdc,                          // ��ǥ ���� ADC��
      latestSteeringAdc,                                     // ���� ���� ADC��
      BroonT870Controller::kSteeringCalibration.leftSafeAdc, // ������ ����ȭ ��ġ +1000���� ���
      BroonT870Controller::kSteeringCalibration.centerAdc,   // ������ ����ȭ ��ġ 0���� ���
      BroonT870Controller::kSteeringCalibration.rightSafeAdc,// �������� ����ȭ ��ġ -1000���� ���
      BroonT870Controller::kSteeringDeadbandAdc,             // �� ���� �̳��� ���� ���� �� ��(������)
      BroonT870Controller::kSteeringMinimumPwm,              // ��� ���Ѱ� (�ʹ� ���� PWM�� �ø�)
      BroonT870Controller::kSteeringMaximumPwm,              // ��� ���Ѱ�
      BroonT870Controller::kSteeringFullPwmErrorPermille);   // ��ü ���� ���� �� �ִ� PWM�� ������ ���� ����

  const int16_t requestedPwm = leftEndpointTarget
      ? BroonT870::limitSteeringPwmNearTarget(rawRequestedPwm,
          activeCommand.steerTargetAdc, latestSteeringAdc,
          BroonT870Controller::kSteeringLeftApproachErrorAdc,
          BroonT870Controller::kSteeringLeftApproachMaxPwm)
      : rawRequestedPwm;
  const bool endpointTarget = leftEndpointTarget || BroonT870::isSteeringEndpointTarget(
      activeCommand.steerTargetAdc,
      BroonT870Controller::kSteeringCalibration.leftSafeAdc,
      BroonT870Controller::kSteeringCalibration.rightSafeAdc,
      BroonT870Controller::kSteeringEndpointTargetBandAdc);
  const uint16_t settleErrorAdc =
      endpointTarget ? BroonT870Controller::kSteeringEndpointSettleErrorAdc
                     : BroonT870Controller::kSteeringSettleErrorAdc;
  const uint16_t restartErrorAdc =
      endpointTarget ? BroonT870Controller::kSteeringEndpointRestartErrorAdc
                     : BroonT870Controller::kSteeringRestartErrorAdc;
  const int16_t stabilizedPwm = BroonT870::stabilizeSteeringPwm(
      steeringStabilizerState, requestedPwm,
      activeCommand.steerTargetAdc, latestSteeringAdc,
      settleErrorAdc, restartErrorAdc,
      leftEndpointTarget ? BroonT870Controller::kSteeringLeftRestartConfirmSamples
                         : BroonT870Controller::kSteeringRestartConfirmSamples);
  const BroonT870::SteeringGuardResult guarded = BroonT870::guardSteeringPwm(
      stabilizedPwm, latestSteeringAdc,
      BroonT870Controller::kSteeringCalibration.leftSafeAdc,    // ���� ���� �Ѱ� ADC��
      BroonT870Controller::kSteeringCalibration.rightSafeAdc,   // ������ ���� �Ѱ� ADC��
      BroonT870Controller::kSteeringApproachBandAdc,            // ���� �Ѱ� ���� ����(�� ���� ���� �ӵ� ����)
      BroonT870Controller::kSteeringMaximumPwm,                 // �ִ� PWM
      BroonT870Controller::kSteeringMinimumPwm,                 // ���� �Ŀ��� ������ �ּ� ��ȿ PWM
      BroonT870Controller::kSteeringRecoveryPwm);               // �Ѱ� ��� �� ���� �ӵ� �� ���� ���� PWM ��ȯ
  if (guarded.sensorFault) {          // ���� ��� �� ���� ���� �����Ǹ�
    steeringSensorFault = true;
    latchControllerFault(FAULT_STEERING_SENSOR, nowMs);
    return;
  }
  if (guarded.configurationFault) {   // ���� ��� �� ���� ���� �����Ǹ�
    latchControllerFault(FAULT_CONFIGURATION, nowMs);
    return;
  }

  const int16_t guardedPwm = guarded.allowedPwm; // ���带 ����� ���� PWM��
  const bool steeringOutputAuthorized =
      outputHardwareInitialized &&      // �ϵ���� �ʱ�ȭ �Ϸ�?
      BROON_ENABLE_ACTUATOR_OUTPUTS &&  // ���� �������� ��� ���?
      outputsAllowed &&                 // ���� �ý��ۿ��� ��� ���?
      !safetyResult.immediateStop;      // ��� ���� ���� ����?
  const int16_t authorizedPwm = steeringOutputAuthorized ? guardedPwm : 0; // �㰡������ guardedPwm, �ƴϸ� 0
  latestSteeringGuardedPwm = guardedPwm;
  latestSteeringAuthorizedPwm = authorizedPwm;
  const BroonT870::SteeringWatchdogResult watchdog =
      BroonT870::updateSteeringWatchdog(
          steeringWatchdogState, latestSteeringAdc, authorizedPwm,
          BroonT870Controller::kSteeringProgressDeltaAdc, // �̸�ŭ ���ؾ� "�����̰� �ִ�"�� ����
          BroonT870Controller::kSteeringNoProgressMs,     // �� �ð� ���� ������ ������ ���� ����
          BroonT870Controller::kSteeringMaxDriveMs,       // �ִ� ���� ���� �ð�(0�̸� fault 4 ��Ȱ��)
          nowMs);                                         // �� ��ġ�� ��� ��ȯ
  if (watchdog.stallFault) {           // ���Ͱ� ������ �� �����̴� ���� �����Ǹ�
    steeringStallFault = true;
    latchControllerFault(FAULT_STEERING_STALL, nowMs);
    return;
  }
  if (watchdog.runtimeFault) {         // �ʹ� ���� ������ ��Ÿ�� ���� �����Ǹ�
    steeringRuntimeFault = true;
    latchControllerFault(FAULT_STEERING_RUNTIME, nowMs);
    return;
  }

  writeMotor(BroonT870Controller::kSteeringPins, steeringMotorOutputState,
             authorizedPwm,                                     // �㰡�� PWM�� ���
             BroonT870Controller::kSteeringDirectionInverted);  // �ʿ�� ���� ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ��/�� ���� ���Ϳ� ����/���� ��� �����Ͽ� PWM ���
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void updateDrive(uint32_t nowMs) {
  if (!controlTickDue) {
    return; // ���� �ֱⰡ �ƴϸ� �ƹ��͵� �� ��
  }
  int16_t requestedDrivePwm = BROON_ENABLE_DRIVE_OUTPUTS
      ? (selectedMode == MODE_ROS ? rosSpeedControlPwm : activeCommand.drivePwm)
      : 0;
  if (selectedMode == MODE_ROS &&
      ((requestedDrivePwm > 0 &&
       measuredAbsoluteKph >= BroonT870Controller::kDriveForwardSpeedLimitKph) ||
      (requestedDrivePwm < 0 &&
       measuredAbsoluteKph >= BroonT870Controller::kDriveReverseSpeedLimitKph))) {
    requestedDrivePwm = 0;
  }
  latestDriveRequestedPwm = requestedDrivePwm;
  const DrivePairResult pair = BroonT870::updateDrivePair(
      drivePairState,                                   // ��/�� ���� ���� ����
      requestedDrivePwm,                                // RC PWM �Ǵ� ROS PI ���
      BroonT870Controller::kDriveForwardMaxPwm,         // ���� �ִ� PWM �Ѱ�
      BroonT870Controller::kDriveReverseMaxPwm,         // ���� �ִ� PWM �Ѱ�
      BroonT870Controller::kDriveAccelerationRampStep,  // ���� �� �� �ֱ�� PWM ��ȭ��
      BroonT870Controller::kDriveDecelerationRampStep,  // ���� �� �� �ֱ�� PWM ��ȭ��
      BroonT870Controller::kDirectionInterlockMs,       // ���� ��ȯ �� ���� ��� �ð�(��� ��� ����)
      nowMs,                                            // ���� �ð�
      safetyResult.immediateStop || !outputsAllowed);   // ��� ���� �ʿ�? �� ��/�� ���� PWM ��� ��� ��ȯ
  latestFrontDrivePwm = pair.frontPwm;
  latestRearDrivePwm = pair.rearPwm;
  writeMotor(BroonT870Controller::kFrontDrivePins, frontMotorOutputState,
             pair.frontPwm,                                       // ���� �� ���� PWM
             BroonT870Controller::kFrontDriveDirectionInverted);  // �ʿ�� ���� ����
  writeMotor(BroonT870Controller::kRearDrivePins, rearMotorOutputState,
             pair.rearPwm,                                        // ���� �� ���� PWM
             BroonT870Controller::kRearDriveDirectionInverted);   // �ʿ�� ���� ����
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: �չ��� ���ڴ��� RPM�� �ӵ�(m/s)�� �ֱ������� ���
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
bool updateFrontEncoderMeasurement(uint32_t nowMs) {
  if (!encoderClockStarted) {
    lastEncoderSampleMs = nowMs; // ù ���� �� ���� �ð� ����
    encoderClockStarted = true;
    return false;
  }
  if (!BroonT870::hasElapsed(nowMs, lastEncoderSampleMs,
                              BroonT870Controller::kEncoderSampleIntervalMs)) {
    return false; // ���ø� �ֱⰡ ���� �� ������ �н�
  }
  const uint32_t sampleTimeMs = nowMs - lastEncoderSampleMs; // �̹� ���ø� ����(ms)
  const long currentCount = atomicFrontEncoderCount();        // ���� ���ڴ� �� ī��Ʈ (�����ϰ� �б�)
  frontEncoderMeasurement.deltaCount =
      currentCount - frontEncoderMeasurement.totalCount;      // �̹� �ֱ⿡ ������ ī��Ʈ
  frontEncoderMeasurement.totalCount = currentCount;          // �� ī��Ʈ ������Ʈ
  frontEncoderMeasurement.rpm = BroonT870::rpmFromCountDelta(
      frontEncoderMeasurement.deltaCount,                     // ��ȭ ī��Ʈ
      BroonT870Controller::countsPerWheelRev,                 // ���� �� ������ ī��Ʈ ��
      sampleTimeMs);                                          // ���� �ð� �� RPM ���
  frontEncoderMeasurement.speedMps = BroonT870::speedMpsFromRpm(
      frontEncoderMeasurement.rpm,                            // �д� ȸ����(RPM)
      BroonT870Controller::wheelCircumferenceM);              // ���� �ѷ�(m) �� �ӵ�(m/s) ���
  measuredAbsoluteKph = frontEncoderMeasurement.speedMps * 3.6f;
  if (measuredAbsoluteKph < 0.0f) measuredAbsoluteKph = -measuredAbsoluteKph;
  frontEncoderMeasurement.calibrated =
      BroonT870Controller::countsPerWheelRev > 0.0f &&        // ������ ī��Ʈ�� �����ư�
      BroonT870Controller::wheelCircumferenceM > 0.0f;        // ���� �ѷ��� ������ ��쿡�� ������ ǥ��
  latestEncoderSampleTimeMs = sampleTimeMs;
  lastEncoderSampleMs = nowMs; // ���� �ֱ� ����� ���� ���� �ð� ����
  return true;
}

void resetRosSpeedControl() {
  BroonT870::resetSpeedPi(rosSpeedPiState);
  BroonT870::resetDriveFeedbackWatchdog(driveFeedbackWatchdogState);
  rosSpeedControlPwm = 0;
}

void updateRosSpeedControl(uint32_t nowMs, bool encoderMeasurementUpdated) {
  const bool driveOutputAuthorized =
      BROON_ENABLE_ACTUATOR_OUTPUTS != 0 && outputsAllowed &&
      !safetyResult.immediateStop;
  if (encoderMeasurementUpdated && selectedMode == MODE_ROS &&
      driveOutputAuthorized) {
    BroonT870::DriveFeedbackWatchdogState overspeedOnlyState = {0UL, false};
    const BroonT870::DriveFeedbackWatchdogResult overspeedCheck =
        BroonT870::updateDriveFeedbackWatchdog(
            overspeedOnlyState, 0.0f, measuredAbsoluteKph,
            frontEncoderMeasurement.deltaCount, 0,
            BroonT870Controller::kDriveFeedbackMinimumPwm,
            BroonT870Controller::kDriveNoFeedbackTimeoutMs,
            BroonT870Controller::kDriveOverspeedLimitKph, nowMs);
    if (overspeedCheck.overspeedFault) {
      driveOverspeedFault = true;
      latchControllerFault(FAULT_DRIVE_OVERSPEED, nowMs);
      return;
    }
  }
  const int8_t requestedGearDirection =
      BroonT870::signOf(activeCommand.drivePwm);
  const bool hillHoldRequested =
      selectedMode == MODE_ROS && activeCommand.valid &&
      !activeCommand.brakeRequested && activeCommand.emergencyStopRequested &&
      activeCommand.targetSpeedKph == 0.0f && requestedGearDirection > 0;
  const bool commandCanDrive =
      selectedMode == MODE_ROS && activeCommand.valid &&
      !activeCommand.brakeRequested &&
      (!activeCommand.emergencyStopRequested || hillHoldRequested) &&
      (activeCommand.targetSpeedKph > 0.0f || hillHoldRequested) &&
      requestedGearDirection != 0;
  if (!commandCanDrive) {
    resetRosSpeedControl();
    rosAppliedGearDirection = 0;
    rosGearStoppedSamples = 0U;
    return;
  }
  if (requestedGearDirection != rosAppliedGearDirection) {
    resetRosSpeedControl();
    if (hillHoldRequested) {
      rosAppliedGearDirection = 1;
    }
    if (!hillHoldRequested) {
      if (encoderMeasurementUpdated) {
        const bool stopped = frontEncoderMeasurement.deltaCount == 0 &&
                             measuredAbsoluteKph == 0.0f &&
                             latestFrontDrivePwm == 0 &&
                             latestRearDrivePwm == 0;
        rosGearStoppedSamples = stopped
            ? static_cast<uint8_t>(rosGearStoppedSamples +
                                   (rosGearStoppedSamples <
                                            BroonT870Controller::kGearShiftStoppedSamples
                                        ? 1U
                                        : 0U))
            : 0U;
      }
      if (rosGearStoppedSamples <
          BroonT870Controller::kGearShiftStoppedSamples) {
        return;
      }
      rosAppliedGearDirection = requestedGearDirection;
      rosGearStoppedSamples = 0U;
    }
  }
  if (!encoderMeasurementUpdated) return;

  if (hillHoldRequested) {
    hillHoldWasRequested = true;
    BroonT870::resetSpeedPi(rosSpeedPiState);
    BroonT870::resetDriveFeedbackWatchdog(driveFeedbackWatchdogState);
    if (frontEncoderMeasurement.deltaCount > 0) {
      rosSpeedControlPwm = 0;
    } else {
      long correction = -frontEncoderMeasurement.deltaCount *
                        BroonT870Controller::kHillHoldCountGainPwm;
      const long maximumCorrection =
          BroonT870Controller::kHillHoldMaximumPwm -
          BroonT870Controller::kHillHoldBasePwm;
      if (correction > maximumCorrection) correction = maximumCorrection;
      rosSpeedControlPwm = BroonT870Controller::kHillHoldBasePwm + correction;
    }
    return;
  }

  if (hillHoldWasRequested) {
    BroonT870::resetSpeedPi(rosSpeedPiState);
    rosSpeedPiState.rampedTargetKph = activeCommand.targetSpeedKph;
    hillHoldWasRequested = false;
  }

  const BroonT870::SpeedPiResult piResult = BroonT870::updateSpeedPi(
      rosSpeedPiState, activeCommand.targetSpeedKph, measuredAbsoluteKph,
      BroonT870Controller::kRosSpeedKp, BroonT870Controller::kRosSpeedKi,
      BroonT870Controller::kRosSpeedDeadbandKph,
      BroonT870Controller::kRosTargetRampKphPerSecond,
      BroonT870Controller::kDriveForwardMaxPwm, latestEncoderSampleTimeMs);
  rosSpeedControlPwm = piResult.pwm * rosAppliedGearDirection;

  if (!driveOutputAuthorized) {
    BroonT870::resetDriveFeedbackWatchdog(driveFeedbackWatchdogState);
    return;
  }
  const BroonT870::DriveFeedbackWatchdogResult watchdog =
      BroonT870::updateDriveFeedbackWatchdog(
          driveFeedbackWatchdogState, activeCommand.targetSpeedKph,
          measuredAbsoluteKph, frontEncoderMeasurement.deltaCount,
          rosSpeedControlPwm, BroonT870Controller::kDriveFeedbackMinimumPwm,
          BroonT870Controller::kDriveNoFeedbackTimeoutMs,
          BroonT870Controller::kDriveOverspeedLimitKph, nowMs);
  if (watchdog.noFeedbackFault) {
    driveNoFeedbackFault = true;
    latchControllerFault(FAULT_DRIVE_NO_FEEDBACK, nowMs);
  } else if (watchdog.overspeedFault) {
    driveOverspeedFault = true;
    latchControllerFault(FAULT_DRIVE_OVERSPEED, nowMs);
  }
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// �Լ�: ���� �ֱ⸶�� ���� ���� ���¸� ROS �Ǵ� �ø��� ����Ϳ� ���
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void publishOrPrintStatus(uint32_t nowMs) {
#if BROON_ENABLE_ROS || BROON_ENABLE_HUMAN_SERIAL // ROS �Ǵ� ����� �д� �ø��� �� �ϳ��� ���� ������
  if (!statusClockStarted) {
    lastStatusMs = nowMs;    // ù ���� �� ���� �ð� ����
    statusClockStarted = true;
    return;
  }
  if (!BroonT870::hasElapsed(nowMs, lastStatusMs,
                              BroonT870Controller::kStatusIntervalMs)) {
    return; // ��� �ֱⰡ ���� �� ������ �н�
  }
  lastStatusMs = nowMs; // ������ ��� �ð� ������Ʈ
#if BROON_ENABLE_ROS // ROS ���� ��ǻ�ͷ� �ǵ�� ����
  const bool emergencyStopActive =
      (selectedMode == MODE_RC && rcStopActive) ||
                                   activeCommand.emergencyStopRequested;
  const bool stopRequested = emergencyStopActive ||          // E-stop ��û�̰ų�
                             activeCommand.brakeRequested || // �극��ũ ��û�̰ų�
                             safetyResult.immediateStop ||   // ��� ���� �����̰ų�
                             !outputsAllowed;                 // ��� �����̸� �� ���� ����
  rosBridge.publishFeedback(frontEncoderMeasurement, latestSteeringAdc,
                            selectedMode, latestFrontDrivePwm,
                            emergencyStopActive, stopRequested);
  rosBridge.publishSafetyStatus(static_cast<uint8_t>(safetyResult.state),
      static_cast<uint8_t>(safetyResult.activeFault), lastStopReason,
      latestThrottleNeutral, latestRcSnapshot, selectedMode, nowMs);    // ���ڴ�, ����ADC, RC ���� ���¸� ROS�� ����
#else // �Ϲ�(�����) �ø��� ���
  Serial.print(F("fw=" BROON_FIRMWARE_ID " state="));
  Serial.print(static_cast<uint8_t>(safetyResult.state));   // ���� ���� ���� ���� ���
  Serial.print(F(" fault="));
  Serial.print(static_cast<uint8_t>(safetyResult.activeFault)); // ���� Ȱ�� ���� �ڵ� ���� ���
  Serial.print(F(" mode="));
  Serial.print(selectedMode == MODE_ROS ? F("ROS") : F("RC"));
  Serial.print(F(" stop="));
  Serial.print(rcStopActive ? 1 : 0);
  Serial.print(F(" rc_s="));
  Serial.print(latestRcSnapshot.steerPulseUs);
  Serial.print(latestRcSnapshot.steerValid ? F("V") : F("X"));
  Serial.print(F(" rc_t="));
  Serial.print(latestRcSnapshot.throttlePulseUs);
  Serial.print(latestRcSnapshot.throttleValid ? F("V") : F("X"));
  Serial.print(F(" aux="));
  Serial.print(latestRcSnapshot.auxPulseUs);
  Serial.print(latestRcSnapshot.auxValid ? F("V") : F("X"));
  const bool auxRange = BroonT870::isRcPulseWithinCalibration(
      latestRcSnapshot.auxPulseUs, BroonT870Controller::kRcAuxCalibration);
  Serial.print(F(" aux_range="));
  Serial.print(auxRange ? 1 : 0);
  Serial.print(F(" aux_sel="));
  if (!latestRcSnapshot.auxValid || !auxRange) Serial.print(F("INVALID"));
  else if (latestRcSnapshot.auxPulseUs <= BroonT870Controller::kAuxRosThresholdUs)
    Serial.print(F("ROS"));
  else if (latestRcSnapshot.auxPulseUs >= BroonT870Controller::kAuxRcThresholdUs)
    Serial.print(F("RC"));
  else Serial.print(F("HOLD"));
  Serial.print(F(" ros_le="));
  Serial.print(BroonT870Controller::kAuxRosThresholdUs);
  Serial.print(F(" rc_ge="));
  Serial.print(BroonT870Controller::kAuxRcThresholdUs);
  Serial.print(F(" drive="));
  Serial.print(latestDriveRequestedPwm);
  Serial.print('/');
  Serial.print(latestFrontDrivePwm);
  Serial.print('/');
  Serial.print(latestRearDrivePwm);
  Serial.print(F(" steer="));
  Serial.print(activeCommand.steerTargetAdc);
  Serial.print('/');
  Serial.print(latestSteeringAdc);
  Serial.print('/');
  Serial.print(latestSteeringAuthorizedPwm);
  Serial.print(F(" kph="));
  Serial.print(measuredAbsoluteKph, 2);
  Serial.print(F(" valid="));
  Serial.print(activeCommand.valid ? 1 : 0);
  Serial.print(F(" neutral="));
  Serial.print(latestThrottleNeutral ? 1 : 0);
  Serial.print(F(" adc_hold="));
  Serial.print(steeringAdcInhibited ? 1 : 0);
  Serial.print(F(" rc_hold="));
  Serial.print(rcDriveSignalHeld ? 1 : 0);
  Serial.print(F(" last_stop="));
  Serial.print(lastStopReason);
  Serial.print(F(" read_us="));
  Serial.print(latestRcReadUs);
  Serial.println();
#endif
#else
  (void)nowMs; // ROS�� �ø��� ���������� �ƹ��͵� �� �� (nowMs �̻�� ��� ����)
#endif
}

} // namespace (�� �߰�ȣ ���� ��� ����/�Լ��� �� ���� �ȿ����� ��ȿ)

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// setup(): �Ƶ��̳� ������ ������ �� �� �� ���� ����Ǵ� �ʱ�ȭ �Լ�
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void setup() {
  configureMotorPins();                       // ��� ���� ���� ��� ���� �����ϰ� �ʱ�ȭ
  configurationValid = validateConfiguration(); // ��� ������ ��ȿ�� �˻� �� ��� ����

  pinMode(BroonT870Controller::kFrontEncoderAPin, INPUT_PULLUP); // ���ڴ� A���� �Է� ���� (���� Ǯ�� ���� ���)
  pinMode(BroonT870Controller::kFrontEncoderBPin, INPUT_PULLUP); // ���ڴ� B���� �Է� ���� (���� Ǯ�� ���� ���)
  previousFrontEncoderState = readFrontEncoderState();           // �ʱ� ���ڴ� ���� �о� ����
  attachInterrupt(digitalPinToInterrupt(BroonT870Controller::kFrontEncoderAPin),
                  frontEncoderAIsr, CHANGE); // A�� ��ȣ ��ȭ(CHANGE) �� frontEncoderAIsr �ڵ� ȣ�� ���
  attachInterrupt(digitalPinToInterrupt(BroonT870Controller::kFrontEncoderBPin),
                  frontEncoderBIsr, CHANGE); // B�� ��ȣ ��ȭ(CHANGE) �� frontEncoderBIsr �ڵ� ȣ�� ���

  pinMode(BroonT870Controller::kStatusLedPin, OUTPUT);          // ���� ǥ�� LED ���� ��� ����
  digitalWrite(BroonT870Controller::kStatusLedPin, LOW);        // ���� LED �������� ����
  rcInput.begin(BroonT870Controller::kRcSteerPin,
                BroonT870Controller::kRcThrottlePin,
                BroonT870Controller::kRcAuxPin);                // Uno A0/A1/A2 RC ��ȣ ���� ����
  BroonT870::resetDrivePair(drivePairState, millis());          // ���� ���� ���� �ʱ�ȭ (���� ���Ͷ� Ÿ�̸� ��)
  safetyState  = {STATE_BOOT_LOCKED, FAULT_NONE, 0UL, false};   // ���� ���¸� "���� ���"���� �ʱ�ȭ
  safetyResult = {STATE_BOOT_LOCKED, FAULT_NONE, false, true};  // ���� ����� "���� ���" ���·� �ʱ�ȭ
  outputsAllowed = false;                                        // ���� ��� ������ ���� (��� ���� ������)

#if BROON_ENABLE_HUMAN_SERIAL          // ����� �ø��� ����� ���� ������
  Serial.begin(115200);                // �ø��� ��� ���� (�ӵ�: 115200 bps)
#endif
#if BROON_ENABLE_ROS                   // ROS ����� ���� ������
  rosBridge.begin();                   // ROS ��� ä�� �ʱ�ȭ
#endif
}

// ����������������������������������������������������������������������������������������������������������������������������������������������������������
// loop(): setup() ���� �Ƶ��̳밡 ���� ������ ���� �ݺ� ����Ǵ� ���� ����
// ����������������������������������������������������������������������������������������������������������������������������������������������������������
void loop() {
#if BROON_ENABLE_ROS
  rosBridge.spinOnce();                      // ROS���� ���� �޽��� �� �� ó�� (������)
#endif
  const uint32_t nowMs = millis();           // ���� �ð� �б� (�Ƶ��̳� ���� �� ��� �и���)
  const uint32_t nowUs = micros();           // ���� �ð� �б� (�Ƶ��̳� ���� �� ��� ����ũ����)
  updateRosCommand(nowMs);                   // �� ROS ��ǻ�� ���� �ֽŰ����� ������Ʈ
  updateInputCommands(nowMs, nowUs);         // �� RC/ROS �Է��� �Ľ��� ������ ���� ����
  const bool encoderUpdated = updateFrontEncoderMeasurement(nowMs); // �� �ӵ� ����
  updateRosSpeedControl(nowMs, encoderUpdated); // �� ROS ��ǥ�ӵ� PI ����
  updateSafety(nowMs);                       // �� ���� ���� �Ǵ� �� ���� ��� ��� ���� ����
  updateSteering(nowMs);                     // �� ���� ���� P���� �� ���� ���� ����
  updateDrive(nowMs);                        // �� ��/�� ���� ���� ��� ��� �� ����
  publishOrPrintStatus(nowMs);               // �� ���� ���¸� ROS �Ǵ� �ø��� ����ͷ� ���
}
