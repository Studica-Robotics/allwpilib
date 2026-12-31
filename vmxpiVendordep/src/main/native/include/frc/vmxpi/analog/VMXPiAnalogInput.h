// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiAnalogInput driver for VMXPi analog input channels.
class VMXPiAnalogInput {
 public:
  explicit VMXPiAnalogInput(int channel);
  ~VMXPiAnalogInput();

  VMXPiAnalogInput(const VMXPiAnalogInput&) = delete;
  VMXPiAnalogInput& operator=(const VMXPiAnalogInput&) = delete;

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
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
  uint8_t m_averageBits = 9;
  uint8_t m_oversampleBits = 0;

  void Reconfigure();
};

}  // namespace frc
