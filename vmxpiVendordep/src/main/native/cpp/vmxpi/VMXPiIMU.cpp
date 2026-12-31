// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiIMU.h>

#include <stdexcept>

namespace frc {

VMXPiIMU::VMXPiIMU() {
  // TODO: initialize hardware
}

double VMXPiIMU::GetYaw() const {
  throw std::runtime_error("VMXPiIMU::GetYaw not implemented");
}

double VMXPiIMU::GetPitch() const {
  throw std::runtime_error("VMXPiIMU::GetPitch not implemented");
}

double VMXPiIMU::GetRoll() const {
  throw std::runtime_error("VMXPiIMU::GetRoll not implemented");
}

double VMXPiIMU::GetCompassHeading() const {
  throw std::runtime_error("VMXPiIMU::GetCompassHeading not implemented");
}

double VMXPiIMU::GetFusedHeading() const {
  throw std::runtime_error("VMXPiIMU::GetFusedHeading not implemented");
}

double VMXPiIMU::GetAngle() const {
  throw std::runtime_error("VMXPiIMU::GetAngle not implemented");
}

double VMXPiIMU::GetRate() const {
  throw std::runtime_error("VMXPiIMU::GetRate not implemented");
}

void VMXPiIMU::ZeroYaw() {
  throw std::runtime_error("VMXPiIMU::ZeroYaw not implemented");
}

void VMXPiIMU::Reset() {
  throw std::runtime_error("VMXPiIMU::Reset not implemented");
}

bool VMXPiIMU::IsConnected() const {
  throw std::runtime_error("VMXPiIMU::IsConnected not implemented");
}

bool VMXPiIMU::IsCalibrating() const {
  throw std::runtime_error("VMXPiIMU::IsCalibrating not implemented");
}

int VMXPiIMU::GetByteCount() const {
  throw std::runtime_error("VMXPiIMU::GetByteCount not implemented");
}

int VMXPiIMU::GetUpdateCount() const {
  throw std::runtime_error("VMXPiIMU::GetUpdateCount not implemented");
}

bool VMXPiIMU::IsMoving() const {
  throw std::runtime_error("VMXPiIMU::IsMoving not implemented");
}

bool VMXPiIMU::IsRotating() const {
  throw std::runtime_error("VMXPiIMU::IsRotating not implemented");
}

bool VMXPiIMU::IsMagneticDisturbance() const {
  throw std::runtime_error("VMXPiIMU::IsMagneticDisturbance not implemented");
}

bool VMXPiIMU::IsMagnetometerCalibrated() const {
  throw std::runtime_error("VMXPiIMU::IsMagnetometerCalibrated not implemented");
}

double VMXPiIMU::GetQuaternionW() const {
  throw std::runtime_error("VMXPiIMU::GetQuaternionW not implemented");
}

double VMXPiIMU::GetQuaternionX() const {
  throw std::runtime_error("VMXPiIMU::GetQuaternionX not implemented");
}

double VMXPiIMU::GetQuaternionY() const {
  throw std::runtime_error("VMXPiIMU::GetQuaternionY not implemented");
}

double VMXPiIMU::GetQuaternionZ() const {
  throw std::runtime_error("VMXPiIMU::GetQuaternionZ not implemented");
}

double VMXPiIMU::GetWorldLinearAccelX() const {
  throw std::runtime_error("VMXPiIMU::GetWorldLinearAccelX not implemented");
}

double VMXPiIMU::GetWorldLinearAccelY() const {
  throw std::runtime_error("VMXPiIMU::GetWorldLinearAccelY not implemented");
}

double VMXPiIMU::GetWorldLinearAccelZ() const {
  throw std::runtime_error("VMXPiIMU::GetWorldLinearAccelZ not implemented");
}

double VMXPiIMU::GetVelocityX() const {
  throw std::runtime_error("VMXPiIMU::GetVelocityX not implemented");
}

double VMXPiIMU::GetVelocityY() const {
  throw std::runtime_error("VMXPiIMU::GetVelocityY not implemented");
}

double VMXPiIMU::GetVelocityZ() const {
  throw std::runtime_error("VMXPiIMU::GetVelocityZ not implemented");
}

double VMXPiIMU::GetDisplacementX() const {
  throw std::runtime_error("VMXPiIMU::GetDisplacementX not implemented");
}

double VMXPiIMU::GetDisplacementY() const {
  throw std::runtime_error("VMXPiIMU::GetDisplacementY not implemented");
}

double VMXPiIMU::GetDisplacementZ() const {
  throw std::runtime_error("VMXPiIMU::GetDisplacementZ not implemented");
}

void VMXPiIMU::ResetDisplacement() {
  throw std::runtime_error("VMXPiIMU::ResetDisplacement not implemented");
}

double VMXPiIMU::GetRawGyroX() const {
  throw std::runtime_error("VMXPiIMU::GetRawGyroX not implemented");
}

double VMXPiIMU::GetRawGyroY() const {
  throw std::runtime_error("VMXPiIMU::GetRawGyroY not implemented");
}

double VMXPiIMU::GetRawGyroZ() const {
  throw std::runtime_error("VMXPiIMU::GetRawGyroZ not implemented");
}

double VMXPiIMU::GetRawAccelX() const {
  throw std::runtime_error("VMXPiIMU::GetRawAccelX not implemented");
}

double VMXPiIMU::GetRawAccelY() const {
  throw std::runtime_error("VMXPiIMU::GetRawAccelY not implemented");
}

double VMXPiIMU::GetRawAccelZ() const {
  throw std::runtime_error("VMXPiIMU::GetRawAccelZ not implemented");
}

double VMXPiIMU::GetRawMagX() const {
  throw std::runtime_error("VMXPiIMU::GetRawMagX not implemented");
}

double VMXPiIMU::GetRawMagY() const {
  throw std::runtime_error("VMXPiIMU::GetRawMagY not implemented");
}

double VMXPiIMU::GetRawMagZ() const {
  throw std::runtime_error("VMXPiIMU::GetRawMagZ not implemented");
}

double VMXPiIMU::GetBarometricPressure() const {
  throw std::runtime_error("VMXPiIMU::GetBarometricPressure not implemented");
}

double VMXPiIMU::GetAltitude() const {
  throw std::runtime_error("VMXPiIMU::GetAltitude not implemented");
}

double VMXPiIMU::GetPressure() const {
  throw std::runtime_error("VMXPiIMU::GetPressure not implemented");
}

double VMXPiIMU::GetTempC() const {
  throw std::runtime_error("VMXPiIMU::GetTempC not implemented");
}

bool VMXPiIMU::IsAltitudeValid() const {
  throw std::runtime_error("VMXPiIMU::IsAltitudeValid not implemented");
}

int VMXPiIMU::GetActualUpdateRate() const {
  throw std::runtime_error("VMXPiIMU::GetActualUpdateRate not implemented");
}

int VMXPiIMU::GetRequestedUpdateRate() const {
  throw std::runtime_error("VMXPiIMU::GetRequestedUpdateRate not implemented");
}

void VMXPiIMU::Stop() {
  throw std::runtime_error("VMXPiIMU::Stop not implemented");
}

}  // namespace frc
