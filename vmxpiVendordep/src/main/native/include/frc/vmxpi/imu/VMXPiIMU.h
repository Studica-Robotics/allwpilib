// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiIMU driver for the VMXPi onboard navX-compatible IMU.
class VMXPiIMU {
 public:
  VMXPiIMU();

  double GetYaw() const;
  double GetPitch() const;
  double GetRoll() const;
  double GetCompassHeading() const;
  double GetFusedHeading() const;
  double GetAngle() const;
  double GetRate() const;
  void ZeroYaw();
  void Reset();
  bool IsConnected() const;
  bool IsCalibrating() const;
  int GetByteCount() const;
  int GetUpdateCount() const;
  bool IsMoving() const;
  bool IsRotating() const;
  bool IsMagneticDisturbance() const;
  bool IsMagnetometerCalibrated() const;
  double GetQuaternionW() const;
  double GetQuaternionX() const;
  double GetQuaternionY() const;
  double GetQuaternionZ() const;
  double GetWorldLinearAccelX() const;
  double GetWorldLinearAccelY() const;
  double GetWorldLinearAccelZ() const;
  double GetVelocityX() const;
  double GetVelocityY() const;
  double GetVelocityZ() const;
  double GetDisplacementX() const;
  double GetDisplacementY() const;
  double GetDisplacementZ() const;
  void ResetDisplacement();
  double GetRawGyroX() const;
  double GetRawGyroY() const;
  double GetRawGyroZ() const;
  double GetRawAccelX() const;
  double GetRawAccelY() const;
  double GetRawAccelZ() const;
  double GetRawMagX() const;
  double GetRawMagY() const;
  double GetRawMagZ() const;
  double GetBarometricPressure() const;
  double GetAltitude() const;
  double GetPressure() const;
  double GetTempC() const;
  bool IsAltitudeValid() const;
  int GetActualUpdateRate() const;
  int GetRequestedUpdateRate() const;
  void Stop();

 private:
  std::shared_ptr<VMXPi> m_vmx;
};

}  // namespace frc
