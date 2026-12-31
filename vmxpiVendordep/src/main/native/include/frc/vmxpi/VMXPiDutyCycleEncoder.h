// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>

namespace frc {

/// VMXPiDutyCycleEncoder driver skeleton for VMXPi.
class VMXPiDutyCycleEncoder {
 public:
  explicit VMXPiDutyCycleEncoder(int channel);
  VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero);

  double Get() const;
  int GetFrequency() const;
  bool IsConnected() const;
  void SetConnectedFrequencyThreshold(int frequency);
  void SetDutyCycleRange(double min, double max);
  void SetAssumedFrequency(double frequencyHz);
  void SetInverted(bool inverted);
  int GetSourceChannel() const;

 private:
  int m_channel;
  double m_fullRange = 1.0;
  double m_expectedZero = 0.0;
};

}  // namespace frc
