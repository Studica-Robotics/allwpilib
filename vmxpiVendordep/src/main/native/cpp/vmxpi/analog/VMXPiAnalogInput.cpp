// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/analog/VMXPiAnalogInput.h>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

VMXPiAnalogInput::VMXPiAnalogInput(int channel)
    : m_channel{channel},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  VMXErrorCode error = 0;
  AccumulatorConfig config;
  config.SetNumAverageBits(static_cast<uint8_t>(m_averageBits));
  config.SetNumOversampleBits(static_cast<uint8_t>(m_oversampleBits));
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_channel),
                         VMXChannelCapability::AccumulatorInput),
          &config, m_resource, &error)) {
    vmxpi::LogError("AnalogInput activation", error);
  }
}

VMXPiAnalogInput::~VMXPiAnalogInput() {
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

int VMXPiAnalogInput::GetValue() const {
  uint32_t value = 0;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.Accumulator_GetInstantaneousValue(m_resource, value,
                                                     &error)) {
      vmxpi::LogError("AnalogInput GetValue", error);
    }
  }
  return static_cast<int>(value);
}

int VMXPiAnalogInput::GetAverageValue() const {
  uint32_t value = 0;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.Accumulator_GetAverageValue(m_resource, value, &error)) {
      vmxpi::LogError("AnalogInput GetAverageValue", error);
    }
  }
  return static_cast<int>(value);
}

double VMXPiAnalogInput::GetVoltage() const {
  uint32_t raw = 0;
  float fullScale = 5.0f;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.Accumulator_GetInstantaneousValue(m_resource, raw, &error);
    m_vmx->io.Accumulator_GetFullScaleVoltage(fullScale, &error);
  }
  return static_cast<double>(raw) * static_cast<double>(fullScale) / 4095.0;
}

double VMXPiAnalogInput::GetAverageVoltage() const {
  float voltage = 0.0f;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    if (!m_vmx->io.Accumulator_GetAverageVoltage(m_resource, voltage, &error)) {
      vmxpi::LogError("AnalogInput GetAverageVoltage", error);
    }
  }
  return static_cast<double>(voltage);
}

int VMXPiAnalogInput::GetChannel() const {
  return m_channel;
}

void VMXPiAnalogInput::SetAverageBits(int bits) {
  m_averageBits = bits;
}

int VMXPiAnalogInput::GetAverageBits() const {
  return m_averageBits;
}

void VMXPiAnalogInput::SetOversampleBits(int bits) {
  m_oversampleBits = bits;
}

int VMXPiAnalogInput::GetOversampleBits() const {
  return m_oversampleBits;
}

}  // namespace frc
