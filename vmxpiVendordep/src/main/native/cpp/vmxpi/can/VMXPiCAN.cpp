// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/can/VMXPiCAN.h>

#include <algorithm>
#include <cstring>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>

namespace frc {

VMXPiCAN::VMXPiCAN(int deviceId)
    : m_deviceId{deviceId},
      m_deviceManufacturer{0},
      m_deviceType{0},
      m_vmx{vmxpi::GetSharedVMXPi()} {}

VMXPiCAN::VMXPiCAN(int deviceId, int deviceManufacturer, int deviceType)
    : m_deviceId{deviceId},
      m_deviceManufacturer{deviceManufacturer},
      m_deviceType{deviceType},
      m_vmx{vmxpi::GetSharedVMXPi()} {}

uint32_t VMXPiCAN::CreateId(int apiId) const {
  uint32_t id = 0;
  id |= (static_cast<uint32_t>(m_deviceType) & 0x1F) << 24;
  id |= (static_cast<uint32_t>(m_deviceManufacturer) & 0xFF) << 16;
  id |= (static_cast<uint32_t>(apiId) & 0x3FF) << 6;
  id |= static_cast<uint32_t>(m_deviceId) & 0x3F;
  return id;
}

void VMXPiCAN::WritePacket(const uint8_t* data, int length, int apiId) {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXCANMessage message{};
  message.messageID = CreateId(apiId);
  int dataSize = data == nullptr ? 0 : std::clamp(length, 0, 8);
  if (data != nullptr && dataSize > 0) {
    message.setData(data, static_cast<uint8_t>(dataSize));
  }
  message.dataSize = static_cast<uint8_t>(dataSize);
  VMXErrorCode error = 0;
  if (!m_vmx->can.SendMessage(message, VMXCAN_SEND_PERIOD_NO_REPEAT,
                              &error)) {
    vmxpi::LogError("CAN WritePacket", error);
  }
}

void VMXPiCAN::WritePacketRepeating(const uint8_t* data, int length,
                                    int apiId, int repeatMs) {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXCANMessage message{};
  message.messageID = CreateId(apiId);
  int dataSize = data == nullptr ? 0 : std::clamp(length, 0, 8);
  if (data != nullptr && dataSize > 0) {
    message.setData(data, static_cast<uint8_t>(dataSize));
  }
  message.dataSize = static_cast<uint8_t>(dataSize);
  VMXErrorCode error = 0;
  if (!m_vmx->can.SendMessage(message, repeatMs, &error)) {
    vmxpi::LogError("CAN WritePacketRepeating", error);
  }
}

void VMXPiCAN::WriteRTRFrame(int length, int apiId) {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXCANMessage message{};
  message.messageID = CreateId(apiId) | VMXCAN_IS_FRAME_REMOTE;
  message.dataSize = static_cast<uint8_t>(std::clamp(length, 0, 8));
  VMXErrorCode error = 0;
  if (!m_vmx->can.SendMessage(message, VMXCAN_SEND_PERIOD_NO_REPEAT,
                              &error)) {
    vmxpi::LogError("CAN WriteRTRFrame", error);
  }
}

void VMXPiCAN::StopPacketRepeating(int apiId) {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXCANMessage message{};
  message.messageID = CreateId(apiId);
  message.dataSize = 0;
  VMXErrorCode error = 0;
  if (!m_vmx->can.SendMessage(message, VMXCAN_SEND_PERIOD_STOP_REPEATING,
                              &error)) {
    vmxpi::LogError("CAN StopPacketRepeating", error);
  }
}

bool VMXPiCAN::Poll(int apiId, CachedMessage* out) {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXCANReceiveStreamHandle stream = vmxpi::GetSharedCANReceiveStream();
  if (stream == 0) {
    return false;
  }
  VMXCANTimestampedMessage message;
  uint64_t sysTimestampUs = 0;
  bool alreadyRetrieved = false;
  VMXErrorCode error = 0;
  if (!m_vmx->can.GetBlackboardEntry(stream, CreateId(apiId), message,
                                     sysTimestampUs, alreadyRetrieved,
                                     &error)) {
    return false;
  }
  if (error == VMXERR_CAN_BLACKBOARD_ENTRY_NOT_PRESENT) {
    return false;
  }
  out->data.length = static_cast<int32_t>(
      std::min<uint8_t>(message.dataSize, 8));
  std::memcpy(out->data.data, message.data,
              static_cast<size_t>(out->data.length));
  out->data.timestamp = message.sysTimeStampUS / 1000;
  out->sysTimestampUs = message.sysTimeStampUS;
  out->valid = true;
  return true;
}

bool VMXPiCAN::ReadPacketNew(int apiId, VMXPiCANData* data) {
  std::lock_guard<std::mutex> lock(m_mutex);
  CachedMessage cached;
  if (!Poll(apiId, &cached)) {
    return false;
  }
  auto it = m_lastNew.find(apiId);
  if (it != m_lastNew.end() && it->second == cached.sysTimestampUs) {
    return false;
  }
  m_lastNew[apiId] = cached.sysTimestampUs;
  *data = cached.data;
  return true;
}

bool VMXPiCAN::ReadPacketLatest(int apiId, VMXPiCANData* data) {
  std::lock_guard<std::mutex> lock(m_mutex);
  CachedMessage cached;
  if (Poll(apiId, &cached)) {
    m_cache[apiId] = cached;
  }
  auto it = m_cache.find(apiId);
  if (it == m_cache.end() || !it->second.valid) {
    return false;
  }
  *data = it->second.data;
  return true;
}

bool VMXPiCAN::ReadPacketTimeout(int apiId, int timeoutMs,
                                 VMXPiCANData* data) {
  std::lock_guard<std::mutex> lock(m_mutex);
  CachedMessage cached;
  if (Poll(apiId, &cached)) {
    m_cache[apiId] = cached;
  }
  auto it = m_cache.find(apiId);
  if (it == m_cache.end() || !it->second.valid) {
    return false;
  }
  uint64_t nowMs = GetTimestampBaseTime();
  if (nowMs < it->second.data.timestamp ||
      nowMs - it->second.data.timestamp > static_cast<uint64_t>(timeoutMs)) {
    return false;
  }
  *data = it->second.data;
  return true;
}

uint64_t VMXPiCAN::GetTimestampBaseTime() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  auto vmx = vmxpi::GetSharedVMXPi();
  if (!vmx || !vmx->IsOpen()) {
    return 0;
  }
  return vmx->time.GetCurrentTotalMicroseconds() / 1000;
}

}  // namespace frc
