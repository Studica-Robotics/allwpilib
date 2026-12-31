// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/vmxpi/pwm/VMXPiPWM.h>

namespace frc {

/// VMXPiServo driver for hobby servos connected to VMXPi PWM outputs.
class VMXPiServo {
 public:
  explicit VMXPiServo(int channel);

  void Set(double value);
  void SetOffline();
  double Get() const;
  void SetAngle(double angle);
  double GetAngle() const;
  int GetChannel() const;

 private:
  VMXPiPWM m_pwm;
};

}  // namespace frc
