// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/imu/VMXPiNavX.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include <frc/geometry/Quaternion.h>
#include <networktables/NTSendableBuilder.h>
#include <units/angle.h>
#include <wpi/sendable/SendableRegistry.h>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

namespace frc {

namespace {

constexpr int16_t kDefaultGyroFullScaleRangeDPS = 2000;
constexpr int16_t kDefaultAccelFullScaleRangeG = 2;

}  // namespace

VMXPiNavX::VMXPiNavX() : VMXPiNavX(NavXComType::kMXP_UART) {}

VMXPiNavX::VMXPiNavX(NavXComType) : VMXPiNavX(NavXComType::kMXP_UART, 50) {}

VMXPiNavX::VMXPiNavX(NavXComType comType, NavXUpdateRate updateRate)
    : VMXPiNavX(comType, static_cast<uint8_t>(updateRate)) {}

VMXPiNavX::VMXPiNavX(NavXComType, uint8_t updateRate)
    : m_vmx{vmxpi::GetSharedVMXPi()},
      m_requestedUpdateRate{updateRate} {
  m_port = 0;
  wpi::SendableRegistry::AddLW(this, "navX-Sensor", m_port);
}

VMXPiNavX::VMXPiNavX(NavXUpdateRate updateRate)
    : VMXPiNavX(NavXComType::kMXP_UART, updateRate) {}

VMXPiNavX::VMXPiNavX(uint8_t updateRate)
    : VMXPiNavX(NavXComType::kMXP_UART, updateRate) {}

VMXPiNavX::~VMXPiNavX() {
  wpi::SendableRegistry::Remove(this);
}

int VMXPiNavX::GetPort() {
  return m_port;
}

float VMXPiNavX::GetPitch() {
  return m_vmx->ahrs.GetPitch();
}

float VMXPiNavX::GetRoll() {
  return m_vmx->ahrs.GetRoll();
}

float VMXPiNavX::GetYaw() {
  return m_vmx->ahrs.GetYaw();
}

float VMXPiNavX::GetCompassHeading() {
  return m_vmx->ahrs.GetCompassHeading();
}

frc::Rotation2d VMXPiNavX::GetRotation2d() {
  return frc::Rotation2d{units::degree_t{-GetAngle()}};
}

frc::Rotation3d VMXPiNavX::GetRotation3d() {
  frc::Quaternion q{GetQuaternionW(), GetQuaternionX(), GetQuaternionY(),
                    GetQuaternionZ()};
  return frc::Rotation3d{q};
}

void VMXPiNavX::ZeroYaw() {
  m_vmx->ahrs.ZeroYaw();
}

bool VMXPiNavX::IsCalibrating() {
  return m_vmx->ahrs.IsCalibrating();
}

bool VMXPiNavX::IsConnected() {
  return m_vmx->ahrs.IsConnected();
}

void VMXPiNavX::Reset() {
  m_vmx->ahrs.Reset();
}

long VMXPiNavX::GetLastSensorTimestamp() {
  return m_vmx->ahrs.GetLastSensorTimestamp();
}

float VMXPiNavX::GetWorldLinearAccelX() {
  return m_vmx->ahrs.GetWorldLinearAccelX();
}

float VMXPiNavX::GetWorldLinearAccelY() {
  return m_vmx->ahrs.GetWorldLinearAccelY();
}

float VMXPiNavX::GetWorldLinearAccelZ() {
  return m_vmx->ahrs.GetWorldLinearAccelZ();
}

void VMXPiNavX::ConfigureVelocity(bool swapAxes, bool invertX, bool invertY,
                                  bool invertZ) {
  m_swapAxes = swapAxes;
  m_invertX = invertX;
  m_invertY = invertY;
  m_invertZ = invertZ;
}

float VMXPiNavX::GetVelocityX() {
  float vx = m_vmx->ahrs.GetVelocityX();
  float vy = m_vmx->ahrs.GetVelocityY();
  if (m_swapAxes) {
    std::swap(vx, vy);
  }
  if (m_invertX) {
    vx = -vx;
  }
  return vx;
}

float VMXPiNavX::GetVelocityY() {
  float vx = m_vmx->ahrs.GetVelocityX();
  float vy = m_vmx->ahrs.GetVelocityY();
  if (m_swapAxes) {
    std::swap(vx, vy);
  }
  if (m_invertY) {
    vy = -vy;
  }
  return vy;
}

float VMXPiNavX::GetVelocityZ() {
  float vz = m_vmx->ahrs.GetVelocityZ();
  return m_invertZ ? -vz : vz;
}

float VMXPiNavX::GetDisplacementX() {
  return m_vmx->ahrs.GetDisplacementX();
}

float VMXPiNavX::GetDisplacementY() {
  return m_vmx->ahrs.GetDisplacementY();
}

float VMXPiNavX::GetDisplacementZ() {
  return m_vmx->ahrs.GetDisplacementZ();
}

float VMXPiNavX::GetRobotCentricVelocityX() {
  const double yaw = GetYaw() * std::numbers::pi / 180.0;
  return static_cast<float>(std::cos(yaw) * GetVelocityX() +
                            std::sin(yaw) * GetVelocityY());
}

float VMXPiNavX::GetRobotCentricVelocityY() {
  const double yaw = GetYaw() * std::numbers::pi / 180.0;
  return static_cast<float>(-std::sin(yaw) * GetVelocityX() +
                            std::cos(yaw) * GetVelocityY());
}

float VMXPiNavX::GetRobotCentricVelocityZ() {
  return GetVelocityZ();
}

double VMXPiNavX::GetAngle() {
  return m_vmx->ahrs.GetAngle() + m_angleAdjustment;
}

double VMXPiNavX::GetRate() {
  return m_vmx->ahrs.GetRate();
}

void VMXPiNavX::SetAngleAdjustment(double angle) {
  m_angleAdjustment = angle;
}

double VMXPiNavX::GetAngleAdjustment() {
  return m_angleAdjustment;
}

float VMXPiNavX::GetRawGyroX() {
  return m_vmx->ahrs.GetRawGyroX();
}

float VMXPiNavX::GetRawGyroY() {
  return m_vmx->ahrs.GetRawGyroY();
}

float VMXPiNavX::GetRawGyroZ() {
  return m_vmx->ahrs.GetRawGyroZ();
}

float VMXPiNavX::GetRawAccelX() {
  return m_vmx->ahrs.GetRawAccelX();
}

float VMXPiNavX::GetRawAccelY() {
  return m_vmx->ahrs.GetRawAccelY();
}

float VMXPiNavX::GetRawAccelZ() {
  return m_vmx->ahrs.GetRawAccelZ();
}

float VMXPiNavX::GetRawMagX() {
  return m_vmx->ahrs.GetRawMagX();
}

float VMXPiNavX::GetRawMagY() {
  return m_vmx->ahrs.GetRawMagY();
}

float VMXPiNavX::GetRawMagZ() {
  return m_vmx->ahrs.GetRawMagZ();
}

float VMXPiNavX::GetBarometricPressure() {
  return m_vmx->ahrs.GetBarometricPressure();
}

float VMXPiNavX::GetAltitude() {
  return m_vmx->ahrs.GetAltitude();
}

bool VMXPiNavX::IsAltitudeValid() {
  return m_vmx->ahrs.IsAltitudeValid();
}

float VMXPiNavX::GetFusedHeading() {
  return m_vmx->ahrs.GetFusedHeading();
}

bool VMXPiNavX::IsMagneticDisturbance() {
  return m_vmx->ahrs.IsMagneticDisturbance();
}

bool VMXPiNavX::IsMagnetometerCalibrated() {
  return m_vmx->ahrs.IsMagnetometerCalibrated();
}

float VMXPiNavX::GetQuaternionW() {
  return m_vmx->ahrs.GetQuaternionW();
}

float VMXPiNavX::GetQuaternionX() {
  return m_vmx->ahrs.GetQuaternionX();
}

float VMXPiNavX::GetQuaternionY() {
  return m_vmx->ahrs.GetQuaternionY();
}

float VMXPiNavX::GetQuaternionZ() {
  return m_vmx->ahrs.GetQuaternionZ();
}

void VMXPiNavX::ResetDisplacement() {
  m_vmx->ahrs.ResetDisplacement();
}

void VMXPiNavX::UpdateDisplacement(float accel_x_g, float accel_y_g,
                                   int update_rate_hz, bool is_moving) {
  m_vmx->ahrs.UpdateDisplacement(accel_x_g, accel_y_g, update_rate_hz,
                                 is_moving);
}

void VMXPiNavX::EnableLogging(bool enable) {
  m_loggingEnabled = enable;
}

void VMXPiNavX::EnableBoardlevelYawReset(bool enable) {
  m_boardlevelYawReset = enable;
}

bool VMXPiNavX::IsBoardlevelYawResetEnabled() {
  return m_boardlevelYawReset;
}

int16_t VMXPiNavX::GetGyroFullScaleRangeDPS() {
  return kDefaultGyroFullScaleRangeDPS;
}

int16_t VMXPiNavX::GetAccelFullScaleRangeG() {
  return kDefaultAccelFullScaleRangeG;
}

VMXPiNavX::BoardYawAxis VMXPiNavX::GetBoardYawAxis() {
  auto axis = m_vmx->ahrs.GetBoardYawAxis();
  BoardYawAxis result{};
  result.board_axis = static_cast<BoardAxis>(axis.board_axis);
  result.up = axis.up;
  return result;
}

std::string VMXPiNavX::GetFirmwareVersion() {
  return m_vmx->ahrs.GetFirmwareVersion();
}

int VMXPiNavX::GetActualUpdateRate() {
  return m_vmx->ahrs.GetActualUpdateRate();
}

int VMXPiNavX::GetRequestedUpdateRate() {
  return static_cast<int>(m_requestedUpdateRate);
}

void VMXPiNavX::InitSendable(nt::NTSendableBuilder& builder) {
  builder.SetSmartDashboardType("Gyro");
  builder.AddDoubleProperty(
      "Value", [this]() { return GetYaw(); }, nullptr);
}

}  // namespace frc
