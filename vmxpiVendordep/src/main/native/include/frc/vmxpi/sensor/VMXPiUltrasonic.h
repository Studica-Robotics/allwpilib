// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <memory>

#include <VMXPi.h>
#include <units/length.h>

#include <frc/vmxpi/dio/VMXPiDigitalOutput.h>

namespace frc {

/// VMXPiUltrasonic driver for ping/echo ultrasonic sensors on VMXPi.
class VMXPiUltrasonic {
 public:
  VMXPiUltrasonic(int pingChannel, int echoChannel);
  ~VMXPiUltrasonic();

  VMXPiUltrasonic(const VMXPiUltrasonic&) = delete;
  VMXPiUltrasonic& operator=(const VMXPiUltrasonic&) = delete;

  void Ping();
  units::meter_t GetRange() const;
  bool IsRangeValid() const;
  int GetEchoChannel() const;

 private:
  int m_pingChannel;
  int m_echoChannel;
  std::shared_ptr<VMXPi> m_vmx;
  VMXPiDigitalOutput m_pingOutput;
  VMXResourceHandle m_echoResource;
  uint32_t m_lastPulseMicroseconds = 0;
};

}  // namespace frc
