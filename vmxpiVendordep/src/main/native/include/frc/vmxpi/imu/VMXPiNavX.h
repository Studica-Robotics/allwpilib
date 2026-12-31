// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <frc/geometry/Rotation2d.h>
#include <frc/geometry/Rotation3d.h>
#include <networktables/NTSendable.h>
#include <wpi/sendable/SendableHelper.h>

#include <VMXPi.h>

namespace frc {

/// VMXPiNavX driver for the VMXPi onboard navX-compatible AHRS.
class VMXPiNavX : public nt::NTSendable,
                  public wpi::SendableHelper<VMXPiNavX> {
 public:
  // Enumeration of all board axes
  enum BoardAxis {
    kBoardAxisX = 0,
    kBoardAxisY = 1,
    kBoardAxisZ = 2,
  };

  // Structure describing the current board orientation w/respect to the IMU
  // axes of measurement.
  struct BoardYawAxis {
    BoardAxis board_axis;
    bool up;
  };

  enum NavXComType {
    kMXP_SPI = 0,
    kMXP_UART = 1,
    kUSB1 = 2,
    kUSB2 = 3,
    kI2C = 4,
  };

  enum NavXUpdateRate {
    k4Hz = 4,
    k5Hz = 5,
    k8Hz = 8,
    k10Hz = 10,
    k20Hz = 20,
    k25Hz = 25,
    k40Hz = 40,
    k50Hz = 50,
    k100Hz = 100,
    k200Hz = 200,
  };

  VMXPiNavX();
  explicit VMXPiNavX(NavXComType comType);
  VMXPiNavX(NavXComType comType, NavXUpdateRate updateRate);
  VMXPiNavX(NavXComType comType, uint8_t updateRate);
  explicit VMXPiNavX(NavXUpdateRate updateRate);
  explicit VMXPiNavX(uint8_t updateRate);

  VMXPiNavX(VMXPiNavX&&) = default;
  VMXPiNavX& operator=(VMXPiNavX&&) = default;
  ~VMXPiNavX();

  int GetPort();
  float GetPitch();
  float GetRoll();
  float GetYaw();
  float GetCompassHeading();
  frc::Rotation2d GetRotation2d();
  frc::Rotation3d GetRotation3d();
  void ZeroYaw();
  bool IsCalibrating();
  bool IsConnected();
  void Reset();
  long GetLastSensorTimestamp();
  float GetWorldLinearAccelX();
  float GetWorldLinearAccelY();
  float GetWorldLinearAccelZ();
  void ConfigureVelocity(bool swapAxes, bool invertX, bool invertY,
                         bool invertZ);
  float GetVelocityX();
  float GetVelocityY();
  float GetVelocityZ();
  float GetDisplacementX();
  float GetDisplacementY();
  float GetDisplacementZ();
  float GetRobotCentricVelocityX();
  float GetRobotCentricVelocityY();
  float GetRobotCentricVelocityZ();
  double GetAngle();
  double GetRate();
  void SetAngleAdjustment(double angle);
  double GetAngleAdjustment();
  float GetRawGyroX();
  float GetRawGyroY();
  float GetRawGyroZ();
  float GetRawAccelX();
  float GetRawAccelY();
  float GetRawAccelZ();
  float GetRawMagX();
  float GetRawMagY();
  float GetRawMagZ();
  float GetBarometricPressure();
  float GetAltitude();
  bool IsAltitudeValid();
  float GetFusedHeading();
  bool IsMagneticDisturbance();
  bool IsMagnetometerCalibrated();
  float GetQuaternionW();
  float GetQuaternionX();
  float GetQuaternionY();
  float GetQuaternionZ();
  void ResetDisplacement();
  void UpdateDisplacement(float accel_x_g, float accel_y_g, int update_rate_hz,
                          bool is_moving);
  void EnableLogging(bool enable);
  void EnableBoardlevelYawReset(bool enable);
  bool IsBoardlevelYawResetEnabled();
  int16_t GetGyroFullScaleRangeDPS();
  int16_t GetAccelFullScaleRangeG();
  BoardYawAxis GetBoardYawAxis();
  std::string GetFirmwareVersion();
  int GetActualUpdateRate();
  int GetRequestedUpdateRate();
  void InitSendable(nt::NTSendableBuilder& builder) override;

 private:
  std::shared_ptr<VMXPi> m_vmx;
  NavXComType m_comType = NavXComType::kMXP_UART;
  int m_port = 0;
  uint8_t m_requestedUpdateRate = 50;
  double m_angleAdjustment = 0.0;
  bool m_swapAxes = false;
  bool m_invertX = false;
  bool m_invertY = false;
  bool m_invertZ = false;
  bool m_loggingEnabled = false;
  bool m_boardlevelYawReset = false;
};

}  // namespace frc
