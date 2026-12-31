// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>

#include <VMXPi.h>

namespace frc {

/// VMXPiI2C driver for I2C devices on the VMXPi I2C bus.
class VMXPiI2C {
 public:
  explicit VMXPiI2C(int deviceAddress);

  int GetDeviceAddress() const;
  bool Transaction(uint8_t* dataToSend, int sendSize, uint8_t* dataReceived,
                   int receiveSize);
  bool AddressOnly();
  bool Write(int registerAddress, uint8_t data);
  bool WriteBulk(uint8_t* data, int count);
  bool Read(int registerAddress, int count, uint8_t* data);
  bool ReadOnly(int count, uint8_t* buffer);
  bool VerifySensor(int registerAddress, int count, const uint8_t* expected);

 private:
  int m_deviceAddress;
  std::shared_ptr<VMXPi> m_vmx;
  VMXResourceHandle m_resource;
};

}  // namespace frc
