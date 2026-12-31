// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiDutyCycleEncoder driver for duty cycle/PWM encoders on VMXPi.
class VMXPiDutyCycleEncoder {
 public:
  explicit VMXPiDutyCycleEncoder(int channel);
  VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero);
  ~VMXPiDutyCycleEncoder();

  VMXPiDutyCycleEncoder(const VMXPiDutyCycleEncoder&) = delete;
  VMXPiDutyCycleEncoder& operator=(const VMXPiDutyCycleEncoder&) = delete;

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
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
  int m_frequencyThreshold = 100;
  double m_sensorMin = 0.0;
  double m_sensorMax = 1.0;
  double m_assumedFrequency = 0.0;
  bool m_inverted = false;
};

}  // namespace frc
