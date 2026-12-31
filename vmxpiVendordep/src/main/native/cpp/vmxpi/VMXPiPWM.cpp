// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiPWM.h>

#include <stdexcept>

namespace frc {

VMXPiPWM::VMXPiPWM(int channel) : m_channel{channel} {
}

void VMXPiPWM::SetSpeed(double) {
  throw std::runtime_error("VMXPiPWM::SetSpeed not implemented");
}

double VMXPiPWM::GetSpeed() const {
  throw std::runtime_error("VMXPiPWM::GetSpeed not implemented");
}

void VMXPiPWM::SetPosition(double) {
  throw std::runtime_error("VMXPiPWM::SetPosition not implemented");
}

double VMXPiPWM::GetPosition() const {
  throw std::runtime_error("VMXPiPWM::GetPosition not implemented");
}

void VMXPiPWM::SetPulseTimeMicroseconds(int) {
  throw std::runtime_error("VMXPiPWM::SetPulseTimeMicroseconds not implemented");
}

int VMXPiPWM::GetPulseTimeMicroseconds() const {
  throw std::runtime_error("VMXPiPWM::GetPulseTimeMicroseconds not implemented");
}

void VMXPiPWM::SetDisabled() {
  throw std::runtime_error("VMXPiPWM::SetDisabled not implemented");
}

void VMXPiPWM::SetZeroLatch() {
  throw std::runtime_error("VMXPiPWM::SetZeroLatch not implemented");
}

void VMXPiPWM::SetAlwaysHighMode() {
  throw std::runtime_error("VMXPiPWM::SetAlwaysHighMode not implemented");
}

int VMXPiPWM::GetChannel() const {
  throw std::runtime_error("VMXPiPWM::GetChannel not implemented");
}

}  // namespace frc
