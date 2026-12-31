// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>

namespace frc {

/// VMXPiAnalogInput driver skeleton for VMXPi.
class VMXPiAnalogInput {
 public:
  VMXPiAnalogInput(int channel);

  int GetValue() const;
  int GetAverageValue() const;
  double GetVoltage() const;
  double GetAverageVoltage() const;
  int GetChannel() const;
  void SetAverageBits(int bits);
  int GetAverageBits() const;
  void SetOversampleBits(int bits);
  int GetOversampleBits() const;

 private:
  int m_channel;
};

}  // namespace frc
