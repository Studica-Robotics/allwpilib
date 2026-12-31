// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/sensor/VMXPiUltrasonic.h>

#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiUltrasonic::VMXPiUltrasonic(int pingChannel, int echoChannel)
    : m_pingChannel{pingChannel},
      m_echoChannel{echoChannel},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_pingOutput{pingChannel},
      m_echoResource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                                INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXErrorCode error = 0;
  InputCaptureConfig config;
  config.SetSlaveMode(InputCaptureConfig::SLAVEMODE_RESET);
  config.SetSlaveModeTriggerSource(InputCaptureConfig::TRIGGER_DYNAMIC);
  config.SetCaptureChannelSource(InputCaptureConfig::CH1,
                                 InputCaptureConfig::CAPTURE_SIGNAL_DYNAMIC);
  config.SetCaptureChannelSource(InputCaptureConfig::CH2,
                                 InputCaptureConfig::CAPTURE_SIGNAL_DYNAMIC);
  bool secondInput = m_vmx->io.ChannelSupportsCapability(
      static_cast<VMXChannelIndex>(m_echoChannel),
      VMXChannelCapability::InputCaptureInput2);
  VMXChannelCapability echoCapability =
      secondInput ? VMXChannelCapability::InputCaptureInput2
                  : VMXChannelCapability::InputCaptureInput;
  if (secondInput) {
    config.SetCaptureChannelActiveEdge(InputCaptureConfig::CH1,
                                       InputCaptureConfig::ACTIVE_FALLING);
    config.SetCaptureChannelActiveEdge(InputCaptureConfig::CH2,
                                       InputCaptureConfig::ACTIVE_RISING);
  } else {
    config.SetCaptureChannelActiveEdge(InputCaptureConfig::CH1,
                                       InputCaptureConfig::ACTIVE_RISING);
    config.SetCaptureChannelActiveEdge(InputCaptureConfig::CH2,
                                       InputCaptureConfig::ACTIVE_FALLING);
  }
  config.SetCaptureChannelPrescaler(InputCaptureConfig::CH1,
                                    InputCaptureConfig::x1);
  config.SetCaptureChannelPrescaler(InputCaptureConfig::CH2,
                                    InputCaptureConfig::x1);
  uint8_t filterNumber =
      config.GetClosestCaptureCaptureFilterNumSamples(2);
  config.SetCaptureChannelFilter(InputCaptureConfig::CH1, filterNumber);
  config.SetCaptureChannelFilter(InputCaptureConfig::CH2, filterNumber);
  config.SetStallAction(InputCaptureConfig::ACTION_NONE);
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_echoChannel),
                         echoCapability),
          &config, m_echoResource, &error)) {
    vmxpi::LogError("Ultrasonic echo activation", error);
  }
}

VMXPiUltrasonic::~VMXPiUltrasonic() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_echoResource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_echoResource, &error);
  }
}

void VMXPiUltrasonic::Ping() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  m_lastPulseMicroseconds = 0;
  if (!m_vmx || !m_vmx->IsOpen() ||
      INVALID_VMX_RESOURCE_HANDLE(m_echoResource)) {
    return;
  }
  // Reset the capture so stale echo data does not linger.
  VMXErrorCode error = 0;
  m_vmx->io.InputCapture_Reset(m_echoResource, &error);
  // Trigger a 10 us pulse on the ping channel.
  m_pingOutput.PulseMicroseconds(10);
  // Bounded polling loop: wait for an echo on chan2.
  constexpr int kTimeoutMs = 25;
  constexpr int kSleepMs = 1;
  for (int elapsed = 0; elapsed < kTimeoutMs; elapsed += kSleepMs) {
    uint32_t chan1 = 0;
    uint32_t chan2 = 0;
    if (m_vmx->io.InputCapture_GetChannelCounts(m_echoResource, chan1, chan2,
                                                &error)) {
      if (chan2 > 0) {
        m_lastPulseMicroseconds = chan2;
        return;
      }
    } else {
      vmxpi::LogError("Ultrasonic Ping", error);
    }
    m_vmx->time.DelayMilliseconds(kSleepMs);
  }
}

units::meter_t VMXPiUltrasonic::GetRange() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (!IsRangeValid()) {
    return units::meter_t{0.0};
  }
  return units::meter_t{static_cast<double>(m_lastPulseMicroseconds) * 1.0e-6 *
                        343.0 / 2.0};
}

bool VMXPiUltrasonic::IsRangeValid() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  return m_lastPulseMicroseconds > 0;
}

int VMXPiUltrasonic::GetEchoChannel() const {
  return m_echoChannel;
}

}  // namespace frc
