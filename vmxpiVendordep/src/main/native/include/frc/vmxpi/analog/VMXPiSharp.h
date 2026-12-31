// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/vmxpi/analog/VMXPiAnalogInput.h>

namespace frc {

/// VMXPiSharp driver for Sharp analog distance sensors on VMXPi.
class VMXPiSharp {
 public:
  explicit VMXPiSharp(int channel);

  double GetVoltage() const;
  double GetDistance() const;
  int GetChannel() const;

 private:
  VMXPiAnalogInput m_analogInput;
};

}  // namespace frc
