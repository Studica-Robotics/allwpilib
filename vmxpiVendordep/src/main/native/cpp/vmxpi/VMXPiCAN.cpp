// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiCAN.h>

#include <stdexcept>

namespace frc {

VMXPiCAN::VMXPiCAN(int deviceId) : m_deviceId{deviceId}, m_deviceManufacturer{0}, m_deviceType{0} {
}

VMXPiCAN::VMXPiCAN(int deviceId, int deviceManufacturer, int deviceType) : m_deviceId{deviceId}, m_deviceManufacturer{deviceManufacturer}, m_deviceType{deviceType} {
}

void VMXPiCAN::WritePacket(const uint8_t*, int, int) {
  throw std::runtime_error("VMXPiCAN::WritePacket not implemented");
}

void VMXPiCAN::WritePacketRepeating(const uint8_t*, int, int, int) {
  throw std::runtime_error("VMXPiCAN::WritePacketRepeating not implemented");
}

void VMXPiCAN::WriteRTRFrame(int, int) {
  throw std::runtime_error("VMXPiCAN::WriteRTRFrame not implemented");
}

void VMXPiCAN::StopPacketRepeating(int) {
  throw std::runtime_error("VMXPiCAN::StopPacketRepeating not implemented");
}

bool VMXPiCAN::ReadPacketNew(int, VMXPiCANData*) {
  throw std::runtime_error("VMXPiCAN::ReadPacketNew not implemented");
}

bool VMXPiCAN::ReadPacketLatest(int, VMXPiCANData*) {
  throw std::runtime_error("VMXPiCAN::ReadPacketLatest not implemented");
}

bool VMXPiCAN::ReadPacketTimeout(int, int, VMXPiCANData*) {
  throw std::runtime_error("VMXPiCAN::ReadPacketTimeout not implemented");
}

uint64_t VMXPiCAN::GetTimestampBaseTime() {
  throw std::runtime_error("VMXPiCAN::GetTimestampBaseTime not implemented");
}

}  // namespace frc
