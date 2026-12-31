// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>

namespace frc {

/// VMXPiDigitalInput driver skeleton for VMXPi.
class VMXPiDigitalInput {
 public:
  explicit VMXPiDigitalInput(int channel);

  bool Get() const;
  int GetChannel() const;

 private:
  int m_channel;
};

}  // namespace frc
