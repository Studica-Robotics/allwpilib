// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiDutyCycleEncoder.h>

#include <stdexcept>

namespace frc {

VMXPiDutyCycleEncoder::VMXPiDutyCycleEncoder(int channel) : m_channel{channel} {
}

VMXPiDutyCycleEncoder::VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero) : m_channel{channel}, m_fullRange{fullRange}, m_expectedZero{expectedZero} {
}

double VMXPiDutyCycleEncoder::Get() const {
  throw std::runtime_error("VMXPiDutyCycleEncoder::Get not implemented");
}

int VMXPiDutyCycleEncoder::GetFrequency() const {
  throw std::runtime_error("VMXPiDutyCycleEncoder::GetFrequency not implemented");
}

bool VMXPiDutyCycleEncoder::IsConnected() const {
  throw std::runtime_error("VMXPiDutyCycleEncoder::IsConnected not implemented");
}

void VMXPiDutyCycleEncoder::SetConnectedFrequencyThreshold(int) {
  throw std::runtime_error("VMXPiDutyCycleEncoder::SetConnectedFrequencyThreshold not implemented");
}

void VMXPiDutyCycleEncoder::SetDutyCycleRange(double, double) {
  throw std::runtime_error("VMXPiDutyCycleEncoder::SetDutyCycleRange not implemented");
}

void VMXPiDutyCycleEncoder::SetAssumedFrequency(double) {
  throw std::runtime_error("VMXPiDutyCycleEncoder::SetAssumedFrequency not implemented");
}

void VMXPiDutyCycleEncoder::SetInverted(bool) {
  throw std::runtime_error("VMXPiDutyCycleEncoder::SetInverted not implemented");
}

int VMXPiDutyCycleEncoder::GetSourceChannel() const {
  throw std::runtime_error("VMXPiDutyCycleEncoder::GetSourceChannel not implemented");
}

}  // namespace frc
