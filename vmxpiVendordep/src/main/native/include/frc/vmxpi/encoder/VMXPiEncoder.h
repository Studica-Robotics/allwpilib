// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiEncoder driver for quadrature encoders on VMXPi.
class VMXPiEncoder {
 public:
  VMXPiEncoder(int aChannel, int bChannel, bool reverseDirection = false);
  ~VMXPiEncoder();

  VMXPiEncoder(const VMXPiEncoder&) = delete;
  VMXPiEncoder& operator=(const VMXPiEncoder&) = delete;

  int Get() const;
  int GetRaw() const;
  void Reset();
  double GetDistance() const;
  double GetRate() const;
  bool GetStopped() const;
  bool GetDirection() const;
  void SetDistancePerPulse(double distancePerPulse);
  double GetDistancePerPulse() const;
  void SetReverseDirection(bool reverseDirection);
  void SetMinRate(double minRate);

 private:
  int m_aChannel;
  int m_bChannel;
  bool m_reverseDirection;
  double m_distancePerPulse = 1.0;
  double m_minRate = 0.0;
  mutable bool m_lastDirection = true;
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
};

}  // namespace frc
