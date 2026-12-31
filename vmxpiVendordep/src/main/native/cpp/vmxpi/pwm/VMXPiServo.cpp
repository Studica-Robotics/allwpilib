// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/pwm/VMXPiServo.h>

#include <algorithm>

namespace frc {

VMXPiServo::VMXPiServo(int channel) : m_pwm{channel} {}

void VMXPiServo::Set(double value) {
  m_pwm.SetPosition(std::clamp(value, 0.0, 1.0));
}

void VMXPiServo::SetOffline() {
  m_pwm.SetDisabled();
}

double VMXPiServo::Get() const {
  return m_pwm.GetPosition();
}

void VMXPiServo::SetAngle(double angle) {
  Set(angle / 180.0);
}

double VMXPiServo::GetAngle() const {
  return Get() * 180.0;
}

int VMXPiServo::GetChannel() const {
  return m_pwm.GetChannel();
}

}  // namespace frc
