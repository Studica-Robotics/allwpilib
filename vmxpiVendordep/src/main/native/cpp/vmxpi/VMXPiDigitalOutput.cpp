// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiDigitalOutput.h>

#include <stdexcept>

namespace frc {

VMXPiDigitalOutput::VMXPiDigitalOutput(int channel) : m_channel{channel} {
}

void VMXPiDigitalOutput::Set(bool) {
  throw std::runtime_error("VMXPiDigitalOutput::Set not implemented");
}

bool VMXPiDigitalOutput::Get() const {
  throw std::runtime_error("VMXPiDigitalOutput::Get not implemented");
}

void VMXPiDigitalOutput::Toggle() {
  throw std::runtime_error("VMXPiDigitalOutput::Toggle not implemented");
}

int VMXPiDigitalOutput::GetChannel() const {
  throw std::runtime_error("VMXPiDigitalOutput::GetChannel not implemented");
}

}  // namespace frc
