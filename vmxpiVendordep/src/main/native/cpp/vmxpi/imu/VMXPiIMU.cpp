// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/imu/VMXPiIMU.h>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

namespace frc {

VMXPiIMU::VMXPiIMU() : m_vmx{vmxpi::GetSharedVMXPi()} {}

double VMXPiIMU::GetYaw() const {
  return m_vmx->ahrs.GetYaw();
}

double VMXPiIMU::GetPitch() const {
  return m_vmx->ahrs.GetPitch();
}

double VMXPiIMU::GetRoll() const {
  return m_vmx->ahrs.GetRoll();
}

double VMXPiIMU::GetCompassHeading() const {
  return m_vmx->ahrs.GetCompassHeading();
}

double VMXPiIMU::GetFusedHeading() const {
  return m_vmx->ahrs.GetFusedHeading();
}

double VMXPiIMU::GetAngle() const {
  return m_vmx->ahrs.GetAngle();
}

double VMXPiIMU::GetRate() const {
  return m_vmx->ahrs.GetRate();
}

void VMXPiIMU::ZeroYaw() {
  m_vmx->ahrs.ZeroYaw();
}

void VMXPiIMU::Reset() {
  m_vmx->ahrs.Reset();
}

bool VMXPiIMU::IsConnected() const {
  return m_vmx->ahrs.IsConnected();
}

bool VMXPiIMU::IsCalibrating() const {
  return m_vmx->ahrs.IsCalibrating();
}

int VMXPiIMU::GetByteCount() const {
  return static_cast<int>(m_vmx->ahrs.GetByteCount());
}

int VMXPiIMU::GetUpdateCount() const {
  return static_cast<int>(m_vmx->ahrs.GetUpdateCount());
}

bool VMXPiIMU::IsMoving() const {
  return m_vmx->ahrs.IsMoving();
}

bool VMXPiIMU::IsRotating() const {
  return m_vmx->ahrs.IsRotating();
}

bool VMXPiIMU::IsMagneticDisturbance() const {
  return m_vmx->ahrs.IsMagneticDisturbance();
}

bool VMXPiIMU::IsMagnetometerCalibrated() const {
  return m_vmx->ahrs.IsMagnetometerCalibrated();
}

double VMXPiIMU::GetQuaternionW() const {
  return m_vmx->ahrs.GetQuaternionW();
}

double VMXPiIMU::GetQuaternionX() const {
  return m_vmx->ahrs.GetQuaternionX();
}

double VMXPiIMU::GetQuaternionY() const {
  return m_vmx->ahrs.GetQuaternionY();
}

double VMXPiIMU::GetQuaternionZ() const {
  return m_vmx->ahrs.GetQuaternionZ();
}

double VMXPiIMU::GetWorldLinearAccelX() const {
  return m_vmx->ahrs.GetWorldLinearAccelX();
}

double VMXPiIMU::GetWorldLinearAccelY() const {
  return m_vmx->ahrs.GetWorldLinearAccelY();
}

double VMXPiIMU::GetWorldLinearAccelZ() const {
  return m_vmx->ahrs.GetWorldLinearAccelZ();
}

double VMXPiIMU::GetVelocityX() const {
  return m_vmx->ahrs.GetVelocityX();
}

double VMXPiIMU::GetVelocityY() const {
  return m_vmx->ahrs.GetVelocityY();
}

double VMXPiIMU::GetVelocityZ() const {
  return m_vmx->ahrs.GetVelocityZ();
}

double VMXPiIMU::GetDisplacementX() const {
  return m_vmx->ahrs.GetDisplacementX();
}

double VMXPiIMU::GetDisplacementY() const {
  return m_vmx->ahrs.GetDisplacementY();
}

double VMXPiIMU::GetDisplacementZ() const {
  return m_vmx->ahrs.GetDisplacementZ();
}

void VMXPiIMU::ResetDisplacement() {
  m_vmx->ahrs.ResetDisplacement();
}

double VMXPiIMU::GetRawGyroX() const {
  return m_vmx->ahrs.GetRawGyroX();
}

double VMXPiIMU::GetRawGyroY() const {
  return m_vmx->ahrs.GetRawGyroY();
}

double VMXPiIMU::GetRawGyroZ() const {
  return m_vmx->ahrs.GetRawGyroZ();
}

double VMXPiIMU::GetRawAccelX() const {
  return m_vmx->ahrs.GetRawAccelX();
}

double VMXPiIMU::GetRawAccelY() const {
  return m_vmx->ahrs.GetRawAccelY();
}

double VMXPiIMU::GetRawAccelZ() const {
  return m_vmx->ahrs.GetRawAccelZ();
}

double VMXPiIMU::GetRawMagX() const {
  return m_vmx->ahrs.GetRawMagX();
}

double VMXPiIMU::GetRawMagY() const {
  return m_vmx->ahrs.GetRawMagY();
}

double VMXPiIMU::GetRawMagZ() const {
  return m_vmx->ahrs.GetRawMagZ();
}

double VMXPiIMU::GetBarometricPressure() const {
  return m_vmx->ahrs.GetBarometricPressure();
}

double VMXPiIMU::GetAltitude() const {
  return m_vmx->ahrs.GetAltitude();
}

double VMXPiIMU::GetPressure() const {
  return m_vmx->ahrs.GetPressure();
}

double VMXPiIMU::GetTempC() const {
  return m_vmx->ahrs.GetTempC();
}

bool VMXPiIMU::IsAltitudeValid() const {
  return m_vmx->ahrs.IsAltitudeValid();
}

int VMXPiIMU::GetActualUpdateRate() const {
  return m_vmx->ahrs.GetActualUpdateRate();
}

int VMXPiIMU::GetRequestedUpdateRate() const {
  return m_vmx->ahrs.GetRequestedUpdateRate();
}

void VMXPiIMU::Stop() {
  m_vmx->ahrs.Stop();
}

}  // namespace frc
