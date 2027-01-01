// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/imu/VMXPiNavX.h>

#include <algorithm>
#include <cmath>
#include <mutex>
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

int PortForComType(VMXPiNavX::NavXComType comType) {
  switch (comType) {
    case VMXPiNavX::kMXP_SPI:
      return 4;
    case VMXPiNavX::kMXP_UART:
      return 1;
    case VMXPiNavX::kUSB1:
      return 2;
    case VMXPiNavX::kUSB2:
      return 3;
    case VMXPiNavX::kI2C:
      return 0;
    default:
      return 0;
  }
}

}  // namespace

VMXPiNavX::VMXPiNavX() : VMXPiNavX(NavXComType::kMXP_UART) {}

VMXPiNavX::VMXPiNavX(NavXComType comType) : VMXPiNavX(comType, 50) {}

VMXPiNavX::VMXPiNavX(NavXComType comType, NavXUpdateRate updateRate)
    : VMXPiNavX(comType, static_cast<uint8_t>(updateRate)) {}

VMXPiNavX::VMXPiNavX(NavXComType comType, uint8_t updateRate)
    : m_vmx{vmxpi::GetSharedVMXPi()},
      m_comType{comType},
      m_requestedUpdateRate{updateRate} {
  m_port = PortForComType(comType);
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetPitch();
}

float VMXPiNavX::GetRoll() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRoll();
}

float VMXPiNavX::GetYaw() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetYaw();
}

float VMXPiNavX::GetCompassHeading() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.ZeroYaw();
}

bool VMXPiNavX::IsCalibrating() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsCalibrating();
}

bool VMXPiNavX::IsConnected() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsConnected();
}

void VMXPiNavX::Reset() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.Reset();
}

long VMXPiNavX::GetLastSensorTimestamp() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetLastSensorTimestamp();
}

float VMXPiNavX::GetWorldLinearAccelX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetWorldLinearAccelX();
}

float VMXPiNavX::GetWorldLinearAccelY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetWorldLinearAccelY();
}

float VMXPiNavX::GetWorldLinearAccelZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  float vz = m_vmx->ahrs.GetVelocityZ();
  return m_invertZ ? -vz : vz;
}

float VMXPiNavX::GetDisplacementX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetDisplacementX();
}

float VMXPiNavX::GetDisplacementY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetDisplacementY();
}

float VMXPiNavX::GetDisplacementZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return m_angleAdjustment;
  }
  return m_vmx->ahrs.GetAngle() + m_angleAdjustment;
}

double VMXPiNavX::GetRate() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRate();
}

void VMXPiNavX::SetAngleAdjustment(double angle) {
  m_angleAdjustment = angle;
}

double VMXPiNavX::GetAngleAdjustment() {
  return m_angleAdjustment;
}

float VMXPiNavX::GetRawGyroX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroX();
}

float VMXPiNavX::GetRawGyroY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroY();
}

float VMXPiNavX::GetRawGyroZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroZ();
}

float VMXPiNavX::GetRawAccelX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelX();
}

float VMXPiNavX::GetRawAccelY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelY();
}

float VMXPiNavX::GetRawAccelZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelZ();
}

float VMXPiNavX::GetRawMagX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagX();
}

float VMXPiNavX::GetRawMagY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagY();
}

float VMXPiNavX::GetRawMagZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagZ();
}

float VMXPiNavX::GetBarometricPressure() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetBarometricPressure();
}

float VMXPiNavX::GetAltitude() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetAltitude();
}

bool VMXPiNavX::IsAltitudeValid() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsAltitudeValid();
}

float VMXPiNavX::GetFusedHeading() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetFusedHeading();
}

bool VMXPiNavX::IsMagneticDisturbance() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsMagneticDisturbance();
}

bool VMXPiNavX::IsMagnetometerCalibrated() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsMagnetometerCalibrated();
}

float VMXPiNavX::GetQuaternionW() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionW();
}

float VMXPiNavX::GetQuaternionX() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionX();
}

float VMXPiNavX::GetQuaternionY() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionY();
}

float VMXPiNavX::GetQuaternionZ() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionZ();
}

void VMXPiNavX::ResetDisplacement() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.ResetDisplacement();
}

void VMXPiNavX::UpdateDisplacement(float accel_x_g, float accel_y_g,
                                   int update_rate_hz, bool is_moving) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.UpdateDisplacement(accel_x_g, accel_y_g, update_rate_hz,
                                 is_moving);
}

void VMXPiNavX::EnableLogging(bool enable) {
  // The onboard AHRS has no SDK setter for logging; keep the stored state for
  // API compatibility.
  m_loggingEnabled = enable;
}

void VMXPiNavX::EnableBoardlevelYawReset(bool enable) {
  // The onboard AHRS has no SDK setter for board-level yaw reset; keep the
  // stored state for API compatibility.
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
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  auto axis = m_vmx->ahrs.GetBoardYawAxis();
  BoardYawAxis result{};
  result.board_axis = static_cast<BoardAxis>(axis.board_axis);
  result.up = axis.up;
  return result;
}

std::string VMXPiNavX::GetFirmwareVersion() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetFirmwareVersion();
}

int VMXPiNavX::GetActualUpdateRate() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetActualUpdateRate();
}

int VMXPiNavX::GetRequestedUpdateRate() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen()) {
    int ahrsRate = m_vmx->ahrs.GetRequestedUpdateRate();
    if (ahrsRate > 0) {
      return ahrsRate;
    }
  }
  return static_cast<int>(m_requestedUpdateRate);
}

void VMXPiNavX::InitSendable(nt::NTSendableBuilder& builder) {
  builder.SetSmartDashboardType("Gyro");
  builder.AddDoubleProperty(
      "Value", [this]() { return GetYaw(); }, nullptr);
}

}  // namespace frc
