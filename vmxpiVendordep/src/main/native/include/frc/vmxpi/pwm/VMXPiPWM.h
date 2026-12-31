// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiPWM driver for VMXPi PWM generator outputs.
class VMXPiPWM {
 public:
  explicit VMXPiPWM(int channel);
  ~VMXPiPWM();

  VMXPiPWM(const VMXPiPWM&) = delete;
  VMXPiPWM& operator=(const VMXPiPWM&) = delete;

  void SetSpeed(double speed);
  double GetSpeed() const;
  void SetPosition(double position);
  double GetPosition() const;
  void SetPulseTimeMicroseconds(int microseconds);
  int GetPulseTimeMicroseconds() const;
  void SetDisabled();
  void SetZeroLatch();
  void SetAlwaysHighMode();
  int GetChannel() const;

 private:
  int m_channel;
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
  int m_portIndex = 0;
  double m_speed = 0.0;
  double m_position = 0.0;
  int m_pulseTimeMicroseconds = 0;
};

}  // namespace frc
