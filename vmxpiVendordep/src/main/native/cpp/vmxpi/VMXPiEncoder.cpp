// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiEncoder.h>

#include <stdexcept>

namespace frc {

VMXPiEncoder::VMXPiEncoder(int aChannel, int bChannel, bool reverseDirection) : m_aChannel{aChannel}, m_bChannel{bChannel}, m_reverseDirection{reverseDirection} {
}

int VMXPiEncoder::Get() const {
  throw std::runtime_error("VMXPiEncoder::Get not implemented");
}

int VMXPiEncoder::GetRaw() const {
  throw std::runtime_error("VMXPiEncoder::GetRaw not implemented");
}

void VMXPiEncoder::Reset() {
  throw std::runtime_error("VMXPiEncoder::Reset not implemented");
}

double VMXPiEncoder::GetDistance() const {
  throw std::runtime_error("VMXPiEncoder::GetDistance not implemented");
}

double VMXPiEncoder::GetRate() const {
  throw std::runtime_error("VMXPiEncoder::GetRate not implemented");
}

bool VMXPiEncoder::GetStopped() const {
  throw std::runtime_error("VMXPiEncoder::GetStopped not implemented");
}

bool VMXPiEncoder::GetDirection() const {
  throw std::runtime_error("VMXPiEncoder::GetDirection not implemented");
}

void VMXPiEncoder::SetDistancePerPulse(double) {
  throw std::runtime_error("VMXPiEncoder::SetDistancePerPulse not implemented");
}

double VMXPiEncoder::GetDistancePerPulse() const {
  throw std::runtime_error("VMXPiEncoder::GetDistancePerPulse not implemented");
}

void VMXPiEncoder::SetReverseDirection(bool) {
  throw std::runtime_error("VMXPiEncoder::SetReverseDirection not implemented");
}

void VMXPiEncoder::SetMinRate(double) {
  throw std::runtime_error("VMXPiEncoder::SetMinRate not implemented");
}

}  // namespace frc
