// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/encoder/VMXPiDutyCycleEncoder.h>

#include <algorithm>
#include <cmath>
#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiDutyCycleEncoder::VMXPiDutyCycleEncoder(int channel)
    : VMXPiDutyCycleEncoder(channel, 1.0, 0.0) {}

VMXPiDutyCycleEncoder::VMXPiDutyCycleEncoder(int channel, double fullRange,
                                             double expectedZero)
    : m_channel{channel},
      m_fullRange{fullRange},
      m_expectedZero{expectedZero},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXErrorCode error = 0;
  PWMCaptureConfig config(1, PWMCaptureConfig::PWMCaptureTimeout::x2);
  config.SetVirtualCounterMode(
      InputCaptureConfig::VC_MODE_DUTYCYCLE_ENCODER);
  config.SetVirtualCounterSource(InputCaptureConfig::VC_SOURCE_CH2);
  config.SetVirtualCounterDutyCycleEncoderLowTicks(256);
  config.SetVirtualCounterDutyCycleEncoderHighTicks(784);
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_channel),
                         VMXChannelCapability::PWMCaptureInput),
          &config, m_resource, &error)) {
    vmxpi::LogError("DutyCycleEncoder activation", error);
  }
}

VMXPiDutyCycleEncoder::~VMXPiDutyCycleEncoder() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

double VMXPiDutyCycleEncoder::Get() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return 0.0;
  }
  uint32_t chan1 = 0;
  uint32_t chan2 = 0;
  VMXErrorCode error = 0;
  bool haveCounts = m_vmx->io.InputCapture_GetChannelCounts(
      m_resource, chan1, chan2, &error);
  double position = 0.0;
  if (haveCounts && chan1 > 7 && chan2 <= chan1) {
    double degrees =
        (static_cast<double>(chan2) * 360.0) /
        static_cast<double>(chan1 - 7);
    double cycleToRemove =
        (7.0 * 360.0) / static_cast<double>(chan1);
    degrees -= cycleToRemove;
    double maxDegrees =
        (4095.0 * 360.0) / static_cast<double>(chan1);
    degrees = std::clamp(degrees, 0.0, maxDegrees);
    position = degrees / 360.0;
  } else if (m_assumedFrequency > 0.0) {
    // Fallback: hardware frequency could not be measured; use the assumed
    // frequency to convert measured high time into a position.
    uint32_t frequencyUs = 0;
    uint32_t dutyCycleUs = 0;
    VMXErrorCode captureError = 0;
    if (m_vmx->io.PWMCapture_GetCount(m_resource, frequencyUs, dutyCycleUs,
                                      &captureError)) {
      double periodUs =
          1000000.0 / m_assumedFrequency;
      position = static_cast<double>(dutyCycleUs) / periodUs;
      position = std::clamp(position, 0.0, 1.0);
    }
  }
  if (m_sensorMax > m_sensorMin) {
    position = (std::clamp(position, m_sensorMin, m_sensorMax) - m_sensorMin) /
               (m_sensorMax - m_sensorMin);
  }
  position = position * m_fullRange - m_expectedZero;
  double result = 0.0;
  if (m_fullRange > 0.0) {
    result = std::fmod(position, m_fullRange);
    if (result < 0.0) {
      result += m_fullRange;
    }
  }
  if (m_inverted) {
    result = m_fullRange - result;
    if (m_fullRange > 0.0) {
      result = std::fmod(result, m_fullRange);
      if (result < 0.0) {
        result += m_fullRange;
      }
    }
  }
  return result;
}

int VMXPiDutyCycleEncoder::GetFrequency() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    return 0;
  }
  uint32_t frequencyUs = 0;
  uint32_t dutyCycleUs = 0;
  VMXErrorCode error = 0;
  if (!m_vmx->io.PWMCapture_GetCount(m_resource, frequencyUs, dutyCycleUs,
                                     &error)) {
    vmxpi::LogError("DutyCycleEncoder GetFrequency", error);
    return 0;
  }
  if (frequencyUs == 0) {
    return 0;
  }
  return static_cast<int>(
      std::lround(1000000.0 / static_cast<double>(frequencyUs)));
}

bool VMXPiDutyCycleEncoder::IsConnected() const {
  return GetFrequency() > m_frequencyThreshold;
}

void VMXPiDutyCycleEncoder::SetConnectedFrequencyThreshold(int frequency) {
  m_frequencyThreshold = std::max(0, frequency);
}

void VMXPiDutyCycleEncoder::SetDutyCycleRange(double min, double max) {
  min = std::clamp(min, 0.0, 1.0);
  max = std::clamp(max, 0.0, 1.0);
  if (min > max) {
    std::swap(min, max);
  }
  m_sensorMin = min;
  m_sensorMax = max;
}

void VMXPiDutyCycleEncoder::SetAssumedFrequency(double frequencyHz) {
  m_assumedFrequency = std::max(0.0, frequencyHz);
}

void VMXPiDutyCycleEncoder::SetInverted(bool inverted) {
  m_inverted = inverted;
}

int VMXPiDutyCycleEncoder::GetSourceChannel() const {
  return m_channel;
}

}  // namespace frc
