// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>

#include <VMXPi.h>

namespace frc {

/// CAN frame data.
struct VMXPiCANData {
  /// Contents of the CAN packet.
  uint8_t data[8] = {};
  /// Length of packet in bytes.
  int32_t length = 0;
  /// CAN frame timestamp in milliseconds.
  uint64_t timestamp = 0;
};

/// VMXPiCAN driver for the VMXPi CAN interface.
class VMXPiCAN {
 public:
  explicit VMXPiCAN(int deviceId);
  VMXPiCAN(int deviceId, int deviceManufacturer, int deviceType);

  void WritePacket(const uint8_t* data, int length, int apiId);
  void WritePacketRepeating(const uint8_t* data, int length, int apiId,
                            int repeatMs);
  void WriteRTRFrame(int length, int apiId);
  void StopPacketRepeating(int apiId);
  bool ReadPacketNew(int apiId, VMXPiCANData* data);
  bool ReadPacketLatest(int apiId, VMXPiCANData* data);
  bool ReadPacketTimeout(int apiId, int timeoutMs, VMXPiCANData* data);
  static uint64_t GetTimestampBaseTime();

 private:
  struct CachedMessage;

  uint32_t CreateId(int apiId) const;
  bool Poll(int apiId, CachedMessage* out);

  int m_deviceId;
  int m_deviceManufacturer;
  int m_deviceType;
  std::shared_ptr<VMXPi> m_vmx;

  struct CachedMessage {
    VMXPiCANData data;
    uint64_t sysTimestampUs = 0;
    bool valid = false;
  };

  std::mutex m_mutex;
  std::unordered_map<int, CachedMessage> m_cache;
  std::unordered_map<int, uint64_t> m_lastNew;
};

}  // namespace frc
