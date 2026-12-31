// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/dio/VMXPiDigitalInput.h>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiDigitalInput::VMXPiDigitalInput(int channel)
    : m_channel{channel},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  VMXErrorCode error = 0;
  DIOConfig config;
  config.SetInputMode(DIOConfig::InputMode::PULLUP);
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_channel),
                         VMXChannelCapability::DigitalInput),
          &config, m_resource, &error)) {
    vmxpi::LogError("DigitalInput activation", error);
  }
}

VMXPiDigitalInput::~VMXPiDigitalInput() {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

bool VMXPiDigitalInput::Get() const {
  std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
  bool value = false;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.DIO_Get(m_resource, value, &error)) {
      vmxpi::LogError("DigitalInput Get", error);
    }
  }
  return value;
}

int VMXPiDigitalInput::GetChannel() const {
  return m_channel;
}

}  // namespace frc
