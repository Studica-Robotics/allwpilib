// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>

namespace frc {

/// VMXPiDigitalOutput driver skeleton for VMXPi.
class VMXPiDigitalOutput {
 public:
  explicit VMXPiDigitalOutput(int channel);

  void Set(bool value);
  bool Get() const;
  void Toggle();
  int GetChannel() const;

 private:
  int m_channel;
};

}  // namespace frc
