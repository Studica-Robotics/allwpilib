// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/pwm/VMXPiMotor.h>

#include <algorithm>

#include <units/voltage.h>

using namespace frc;

VMXPiMotor::VMXPiMotor(int channel) : m_pwm{channel} {
  m_pwm.SetSpeed(0.0);
  m_pwm.SetZeroLatch();
}

void VMXPiMotor::Set(double speed) {
  if (m_isInverted) {
    speed = -speed;
  }
  m_pwm.SetSpeed(speed);
}

void VMXPiMotor::SetVoltage(units::volt_t output) {
  double speed = static_cast<double>(output) / 12.0;
  Set(speed);
}

double VMXPiMotor::Get() const {
  double speed = m_pwm.GetSpeed();
  return m_isInverted ? -speed : speed;
}

void VMXPiMotor::SetInverted(bool isInverted) {
  m_isInverted = isInverted;
}

bool VMXPiMotor::GetInverted() const {
  return m_isInverted;
}

void VMXPiMotor::Disable() {
  m_pwm.SetDisabled();
}

void VMXPiMotor::StopMotor() {
  m_pwm.SetDisabled();
}

int VMXPiMotor::GetChannel() const {
  return m_pwm.GetChannel();
}
