// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/analog/VMXPiSharp.h>

#include <cmath>

namespace frc {

VMXPiSharp::VMXPiSharp(int channel) : m_analogInput{channel} {}

double VMXPiSharp::GetVoltage() const {
  return m_analogInput.GetAverageVoltage();
}

double VMXPiSharp::GetDistance() const {
  double voltage = GetVoltage();
  if (voltage <= 0.0) {
    return -1.0;
  }
  return std::pow(voltage, -1.2045) * 27.726;
}

int VMXPiSharp::GetChannel() const {
  return m_analogInput.GetChannel();
}

}  // namespace frc
