// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiAnalogInput.h>

#include <stdexcept>

namespace frc {

VMXPiAnalogInput::VMXPiAnalogInput(int channel) : m_channel{channel} {
}

int VMXPiAnalogInput::GetValue() const {
  throw std::runtime_error("VMXPiAnalogInput::GetValue not implemented");
}

int VMXPiAnalogInput::GetAverageValue() const {
  throw std::runtime_error("VMXPiAnalogInput::GetAverageValue not implemented");
}

double VMXPiAnalogInput::GetVoltage() const {
  throw std::runtime_error("VMXPiAnalogInput::GetVoltage not implemented");
}

double VMXPiAnalogInput::GetAverageVoltage() const {
  throw std::runtime_error("VMXPiAnalogInput::GetAverageVoltage not implemented");
}

int VMXPiAnalogInput::GetChannel() const {
  throw std::runtime_error("VMXPiAnalogInput::GetChannel not implemented");
}

void VMXPiAnalogInput::SetAverageBits(int) {
  throw std::runtime_error("VMXPiAnalogInput::SetAverageBits not implemented");
}

int VMXPiAnalogInput::GetAverageBits() const {
  throw std::runtime_error("VMXPiAnalogInput::GetAverageBits not implemented");
}

void VMXPiAnalogInput::SetOversampleBits(int) {
  throw std::runtime_error("VMXPiAnalogInput::SetOversampleBits not implemented");
}

int VMXPiAnalogInput::GetOversampleBits() const {
  throw std::runtime_error("VMXPiAnalogInput::GetOversampleBits not implemented");
}

}  // namespace frc
