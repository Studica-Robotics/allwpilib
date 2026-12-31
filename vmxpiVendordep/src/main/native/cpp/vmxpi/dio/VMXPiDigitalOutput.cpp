// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/dio/VMXPiDigitalOutput.h>

#include <algorithm>
#include <mutex>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiDigitalOutput::VMXPiDigitalOutput(int channel)
    : m_channel{channel},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXErrorCode error = 0;
  DIOConfig config(DIOConfig::OutputMode::PUSHPULL);
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_channel),
                         VMXChannelCapability::DigitalOutput),
          &config, m_resource, &error)) {
    vmxpi::LogError("DigitalOutput activation", error);
  }
}

VMXPiDigitalOutput::~VMXPiDigitalOutput() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

void VMXPiDigitalOutput::Set(bool value) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.DIO_Set(m_resource, value, &error)) {
      vmxpi::LogError("DigitalOutput Set", error);
    }
  }
}

bool VMXPiDigitalOutput::Get() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  bool value = false;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.DIO_Get(m_resource, value, &error)) {
      vmxpi::LogError("DigitalOutput Get", error);
    }
  }
  return value;
}

void VMXPiDigitalOutput::Toggle() {
  Set(!Get());
}

void VMXPiDigitalOutput::PulseMicroseconds(int microseconds) {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  microseconds = std::max(microseconds, 0);
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.DIO_Pulse(
            m_resource, true, static_cast<uint32_t>(microseconds), &error)) {
      vmxpi::LogError("DigitalOutput Pulse", error);
    }
  }
}

int VMXPiDigitalOutput::GetChannel() const {
  return m_channel;
}

}  // namespace frc
