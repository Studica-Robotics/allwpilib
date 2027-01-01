// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/imu/VMXPiIMU.h>

#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

namespace frc {

VMXPiIMU::VMXPiIMU() : m_vmx{vmxpi::GetSharedVMXPi()} {}

double VMXPiIMU::GetYaw() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetYaw();
}

double VMXPiIMU::GetPitch() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetPitch();
}

double VMXPiIMU::GetRoll() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRoll();
}

double VMXPiIMU::GetCompassHeading() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetCompassHeading();
}

double VMXPiIMU::GetFusedHeading() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetFusedHeading();
}

double VMXPiIMU::GetAngle() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetAngle();
}

double VMXPiIMU::GetRate() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRate();
}

void VMXPiIMU::ZeroYaw() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.ZeroYaw();
}

void VMXPiIMU::Reset() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.Reset();
}

bool VMXPiIMU::IsConnected() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsConnected();
}

bool VMXPiIMU::IsCalibrating() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsCalibrating();
}

int VMXPiIMU::GetByteCount() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return static_cast<int>(m_vmx->ahrs.GetByteCount());
}

int VMXPiIMU::GetUpdateCount() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return static_cast<int>(m_vmx->ahrs.GetUpdateCount());
}

bool VMXPiIMU::IsMoving() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsMoving();
}

bool VMXPiIMU::IsRotating() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsRotating();
}

bool VMXPiIMU::IsMagneticDisturbance() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsMagneticDisturbance();
}

bool VMXPiIMU::IsMagnetometerCalibrated() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsMagnetometerCalibrated();
}

double VMXPiIMU::GetQuaternionW() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionW();
}

double VMXPiIMU::GetQuaternionX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionX();
}

double VMXPiIMU::GetQuaternionY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionY();
}

double VMXPiIMU::GetQuaternionZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetQuaternionZ();
}

double VMXPiIMU::GetWorldLinearAccelX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetWorldLinearAccelX();
}

double VMXPiIMU::GetWorldLinearAccelY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetWorldLinearAccelY();
}

double VMXPiIMU::GetWorldLinearAccelZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetWorldLinearAccelZ();
}

double VMXPiIMU::GetVelocityX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetVelocityX();
}

double VMXPiIMU::GetVelocityY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetVelocityY();
}

double VMXPiIMU::GetVelocityZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetVelocityZ();
}

double VMXPiIMU::GetDisplacementX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetDisplacementX();
}

double VMXPiIMU::GetDisplacementY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetDisplacementY();
}

double VMXPiIMU::GetDisplacementZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetDisplacementZ();
}

void VMXPiIMU::ResetDisplacement() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.ResetDisplacement();
}

double VMXPiIMU::GetRawGyroX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroX();
}

double VMXPiIMU::GetRawGyroY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroY();
}

double VMXPiIMU::GetRawGyroZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawGyroZ();
}

double VMXPiIMU::GetRawAccelX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelX();
}

double VMXPiIMU::GetRawAccelY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelY();
}

double VMXPiIMU::GetRawAccelZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawAccelZ();
}

double VMXPiIMU::GetRawMagX() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagX();
}

double VMXPiIMU::GetRawMagY() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagY();
}

double VMXPiIMU::GetRawMagZ() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRawMagZ();
}

double VMXPiIMU::GetBarometricPressure() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetBarometricPressure();
}

double VMXPiIMU::GetAltitude() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetAltitude();
}

double VMXPiIMU::GetPressure() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetPressure();
}

double VMXPiIMU::GetTempC() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetTempC();
}

bool VMXPiIMU::IsAltitudeValid() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.IsAltitudeValid();
}

int VMXPiIMU::GetActualUpdateRate() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetActualUpdateRate();
}

int VMXPiIMU::GetRequestedUpdateRate() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return {};
  }
  return m_vmx->ahrs.GetRequestedUpdateRate();
}

void VMXPiIMU::Stop() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  m_vmx->ahrs.Stop();
}

}  // namespace frc
