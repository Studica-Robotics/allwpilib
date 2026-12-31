// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>

namespace frc {

/// VMXPiPWM driver skeleton for VMXPi.
class VMXPiPWM {
 public:
  explicit VMXPiPWM(int channel);

  void SetSpeed(double speed);
  double GetSpeed() const;
  void SetPosition(double position);
  double GetPosition() const;
  void SetPulseTimeMicroseconds(int microseconds);
  int GetPulseTimeMicroseconds() const;
  void SetDisabled();
  void SetZeroLatch();
  void SetAlwaysHighMode();
  int GetChannel() const;

 private:
  int m_channel;
};

}  // namespace frc
