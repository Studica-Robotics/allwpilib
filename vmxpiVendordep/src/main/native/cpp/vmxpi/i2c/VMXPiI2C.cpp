// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/i2c/VMXPiI2C.h>

#include <algorithm>
#include <mutex>
#include <vector>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>

namespace frc {

VMXPiI2C::VMXPiI2C(int deviceAddress)
    : m_deviceAddress{deviceAddress},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{vmxpi::GetSharedI2CResource()} {}

int VMXPiI2C::GetDeviceAddress() const {
  return m_deviceAddress;
}

bool VMXPiI2C::Transaction(uint8_t* dataToSend, int sendSize,
                           uint8_t* dataReceived, int receiveSize) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return false;
  }
  VMXErrorCode error = 0;
  return m_vmx->io.I2C_Transaction(
      m_resource, static_cast<uint8_t>(m_deviceAddress), dataToSend,
      static_cast<uint16_t>(sendSize), dataReceived,
      static_cast<uint16_t>(receiveSize), &error);
}

bool VMXPiI2C::AddressOnly() {
  return Transaction(nullptr, 0, nullptr, 0);
}

bool VMXPiI2C::Write(int registerAddress, uint8_t data) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return false;
  }
  VMXErrorCode error = 0;
  return m_vmx->io.I2C_Write(m_resource,
                             static_cast<uint8_t>(m_deviceAddress),
                             static_cast<uint8_t>(registerAddress), &data, 1,
                             &error);
}

bool VMXPiI2C::WriteBulk(uint8_t* data, int count) {
  return Transaction(data, count, nullptr, 0);
}

bool VMXPiI2C::Read(int registerAddress, int count, uint8_t* data) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource) || data == nullptr ||
      count < 1) {
    return false;
  }
  VMXErrorCode error = 0;
  return m_vmx->io.I2C_Read(m_resource,
                            static_cast<uint8_t>(m_deviceAddress),
                            static_cast<uint8_t>(registerAddress), data,
                            count, &error);
}

bool VMXPiI2C::ReadOnly(int count, uint8_t* buffer) {
  return Transaction(nullptr, 0, buffer, count);
}

bool VMXPiI2C::VerifySensor(int registerAddress, int count,
                            const uint8_t* expected) {
  if (expected == nullptr || count < 1) {
    return false;
  }
  std::vector<uint8_t> data(static_cast<size_t>(count));
  if (!Read(registerAddress, count, data.data())) {
    return false;
  }
  return std::equal(data.begin(), data.end(), expected);
}

}  // namespace frc
