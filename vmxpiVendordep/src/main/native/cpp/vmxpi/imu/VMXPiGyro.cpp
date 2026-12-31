// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/RobotBase.h>
#include <frc/vmxpi/imu/VMXPiGyro.h>

#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

using namespace frc;

VMXPiGyro::VMXPiGyro() : m_simDevice("Gyro:VMXPiGyro"), m_vmx{vmxpi::GetSharedVMXPi()} {
  if (m_simDevice) {
    m_simDevice.CreateBoolean("init", hal::SimDevice::kOutput, true);
    m_simRateX =
        m_simDevice.CreateDouble("rate_x", hal::SimDevice::kInput, 0.0);
    m_simRateY =
        m_simDevice.CreateDouble("rate_y", hal::SimDevice::kInput, 0.0);
    m_simRateZ =
        m_simDevice.CreateDouble("rate_z", hal::SimDevice::kInput, 0.0);
    m_simAngleX =
        m_simDevice.CreateDouble("angle_x", hal::SimDevice::kInput, 0.0);
    m_simAngleY =
        m_simDevice.CreateDouble("angle_y", hal::SimDevice::kInput, 0.0);
    m_simAngleZ =
        m_simDevice.CreateDouble("angle_z", hal::SimDevice::kInput, 0.0);
  }
}

units::radian_t VMXPiGyro::GetAngle() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  return GetAngleZ();
}

units::radians_per_second_t VMXPiGyro::GetRate() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  return GetRateZ();
}

units::radians_per_second_t VMXPiGyro::GetRateX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simRateX) {
    return units::degrees_per_second_t{m_simRateX.Get()};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degrees_per_second_t{m_vmx->ahrs.GetRawGyroX()};
  }
  return 0.0_rad_per_s;
}

units::radians_per_second_t VMXPiGyro::GetRateY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simRateY) {
    return units::degrees_per_second_t{m_simRateY.Get()};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degrees_per_second_t{m_vmx->ahrs.GetRawGyroY()};
  }
  return 0.0_rad_per_s;
}

units::radians_per_second_t VMXPiGyro::GetRateZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simRateZ) {
    return units::degrees_per_second_t{m_simRateZ.Get()};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degrees_per_second_t{m_vmx->ahrs.GetRate()};
  }
  return 0.0_rad_per_s;
}

units::radian_t VMXPiGyro::GetAngleX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simAngleX) {
    return units::degree_t{m_simAngleX.Get() - m_angleXOffset};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degree_t{m_vmx->ahrs.GetRoll() - m_angleXOffset};
  }
  return 0.0_rad;
}

units::radian_t VMXPiGyro::GetAngleY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simAngleY) {
    return units::degree_t{m_simAngleY.Get() - m_angleYOffset};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degree_t{m_vmx->ahrs.GetPitch() - m_angleYOffset};
  }
  return 0.0_rad;
}

units::radian_t VMXPiGyro::GetAngleZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simAngleZ) {
    return units::degree_t{m_simAngleZ.Get() - m_angleZOffset};
  }
  if (m_vmx && m_vmx->IsOpen()) {
    return units::degree_t{m_vmx->ahrs.GetYaw() - m_angleZOffset};
  }
  return 0.0_rad;
}

void VMXPiGyro::Reset() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (frc::RobotBase::IsSimulation() && m_simAngleX) {
    m_angleXOffset = m_simAngleX.Get();
    m_angleYOffset = m_simAngleY.Get();
    m_angleZOffset = m_simAngleZ.Get();
  }
  if (m_vmx && m_vmx->IsOpen()) {
    m_vmx->ahrs.ZeroYaw();
  }
}
