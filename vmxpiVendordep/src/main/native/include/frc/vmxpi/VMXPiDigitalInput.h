// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiDigitalInput driver for VMXPi digital input channels.
class VMXPiDigitalInput {
 public:
  explicit VMXPiDigitalInput(int channel);
  ~VMXPiDigitalInput();

  VMXPiDigitalInput(const VMXPiDigitalInput&) = delete;
  VMXPiDigitalInput& operator=(const VMXPiDigitalInput&) = delete;

  bool Get() const;
  int GetChannel() const;

 private:
  int m_channel;
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
};

}  // namespace frc
