// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/VMXPiI2C.h>

#include <stdexcept>

namespace frc {

VMXPiI2C::VMXPiI2C(int deviceAddress) : m_deviceAddress{deviceAddress} {
}

int VMXPiI2C::GetDeviceAddress() const {
  throw std::runtime_error("VMXPiI2C::GetDeviceAddress not implemented");
}

bool VMXPiI2C::Transaction(uint8_t*, int, uint8_t*, int) {
  throw std::runtime_error("VMXPiI2C::Transaction not implemented");
}

bool VMXPiI2C::AddressOnly() {
  throw std::runtime_error("VMXPiI2C::AddressOnly not implemented");
}

bool VMXPiI2C::Write(int, uint8_t) {
  throw std::runtime_error("VMXPiI2C::Write not implemented");
}

bool VMXPiI2C::WriteBulk(uint8_t*, int) {
  throw std::runtime_error("VMXPiI2C::WriteBulk not implemented");
}

bool VMXPiI2C::Read(int, int, uint8_t*) {
  throw std::runtime_error("VMXPiI2C::Read not implemented");
}

bool VMXPiI2C::ReadOnly(int, uint8_t*) {
  throw std::runtime_error("VMXPiI2C::ReadOnly not implemented");
}

bool VMXPiI2C::VerifySensor(int, int, const uint8_t*) {
  throw std::runtime_error("VMXPiI2C::VerifySensor not implemented");
}

}  // namespace frc
