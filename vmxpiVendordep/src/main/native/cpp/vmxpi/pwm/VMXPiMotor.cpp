// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/pwm/VMXPiMotor.h>

using namespace frc;

VMXPiMotor::VMXPiMotor(int channel) : PWMMotorController("VMXPi Motor", channel) {
  m_pwm.SetPeriodMultiplier(PWM::kPeriodMultiplier_1X);
  m_pwm.SetSpeed(0.0);
  m_pwm.SetZeroLatch();
}
