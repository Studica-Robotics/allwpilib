// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiDigitalInput.h>

#include <stdexcept>

namespace frc {

VMXPiDigitalInput::VMXPiDigitalInput(int channel) : m_channel{channel} {
}

bool VMXPiDigitalInput::Get() const {
  throw std::runtime_error("VMXPiDigitalInput::Get not implemented");
}

int VMXPiDigitalInput::GetChannel() const {
  throw std::runtime_error("VMXPiDigitalInput::GetChannel not implemented");
}

}  // namespace frc
