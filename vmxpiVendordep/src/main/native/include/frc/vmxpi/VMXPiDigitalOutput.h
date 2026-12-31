// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiDigitalOutput driver for VMXPi digital output channels.
class VMXPiDigitalOutput {
 public:
  explicit VMXPiDigitalOutput(int channel);
  ~VMXPiDigitalOutput();

  VMXPiDigitalOutput(const VMXPiDigitalOutput&) = delete;
  VMXPiDigitalOutput& operator=(const VMXPiDigitalOutput&) = delete;

  void Set(bool value);
  bool Get() const;
  void Toggle();
  void PulseMicroseconds(int microseconds);
  int GetChannel() const;

 private:
  int m_channel;
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
};

}  // namespace frc
