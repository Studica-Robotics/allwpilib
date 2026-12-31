// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/encoder/VMXPiEncoder.h>

#include <algorithm>
#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiEncoder::VMXPiEncoder(int aChannel, int bChannel, bool reverseDirection)
    : m_aChannel{aChannel},
      m_bChannel{bChannel},
      m_reverseDirection{reverseDirection},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXErrorCode error = 0;
  EncoderConfig config(EncoderConfig::EncoderEdge::x4);
  VMXChannelInfo aChannelInfo(static_cast<VMXChannelIndex>(m_aChannel),
                              VMXChannelCapability::EncoderAInput);
  VMXChannelInfo bChannelInfo(static_cast<VMXChannelIndex>(m_bChannel),
                              VMXChannelCapability::EncoderBInput);
  if (!m_vmx->io.ActivateDualchannelResource(aChannelInfo, bChannelInfo,
                                             &config, m_resource, &error)) {
    vmxpi::LogError("Encoder activation", error);
  }
}

VMXPiEncoder::~VMXPiEncoder() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

int VMXPiEncoder::Get() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  int32_t count = 0;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.Encoder_GetCount(m_resource, count, &error)) {
      vmxpi::LogError("Encoder Get", error);
    }
  }
  if (m_reverseDirection) {
    count = -count;
  }
  return static_cast<int>(count);
}

int VMXPiEncoder::GetRaw() const {
  return Get();
}

void VMXPiEncoder::Reset() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.Encoder_Reset(m_resource, &error)) {
      vmxpi::LogError("Encoder Reset", error);
    }
  }
}

double VMXPiEncoder::GetDistance() const {
  return static_cast<double>(Get()) * m_distancePerPulse;
}

double VMXPiEncoder::GetRate() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return 0.0;
  }
  uint16_t periodUs = 0;
  VMXErrorCode error = 0;
  if (!m_vmx->io.Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs,
                                                        &error)) {
    vmxpi::LogError("Encoder GetRate", error);
    return 0.0;
  }
  if (periodUs == 0) {
    return 0.0;
  }
  // x4 encoding: one pulse period corresponds to 4 edges, so the rate is
  // distancePerPulse / (periodUs * 1e-6), not divided by 2.
  return m_distancePerPulse /
         (static_cast<double>(periodUs) * 1.0e-6);
}

bool VMXPiEncoder::GetStopped() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return true;
  }
  uint16_t periodUs = 0;
  VMXErrorCode error = 0;
  if (!m_vmx->io.Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs,
                                                        &error)) {
    vmxpi::LogError("Encoder GetStopped", error);
    return true;
  }
  if (periodUs == 0) {
    return true;
  }
  if (m_minRate <= 0.0) {
    return false;
  }
  double rate = m_distancePerPulse /
                (static_cast<double>(periodUs) * 1.0e-6);
  return std::abs(rate) < m_minRate;
}

bool VMXPiEncoder::GetDirection() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXIO::EncoderDirection direction = VMXIO::EncoderForward;
  bool directionValid = false;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (m_vmx->io.Encoder_GetDirection(m_resource, direction, &error)) {
      directionValid = true;
      m_lastDirection = (direction == VMXIO::EncoderForward);
    } else {
      vmxpi::LogError("Encoder GetDirection", error);
    }
  }
  bool forward =
      directionValid ? (direction == VMXIO::EncoderForward) : m_lastDirection;
  return m_reverseDirection ? !forward : forward;
}

void VMXPiEncoder::SetDistancePerPulse(double distancePerPulse) {
  m_distancePerPulse = distancePerPulse;
}

double VMXPiEncoder::GetDistancePerPulse() const {
  return m_distancePerPulse;
}

void VMXPiEncoder::SetReverseDirection(bool reverseDirection) {
  m_reverseDirection = reverseDirection;
}

void VMXPiEncoder::SetMinRate(double minRate) {
  m_minRate = minRate;
}

}  // namespace frc
