// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/pwm/VMXPiPWM.h>

#include <algorithm>
#include <cmath>

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc {

namespace {

constexpr uint32_t kPwmFrequencyHz = 200;
constexpr int kMaxDutyCycle = 5000;

void SetDutyCycle(VMXPi& vmx, VMXResourceHandle resource, int portIndex,
                  int dutyCycle) {
  VMXErrorCode error = 0;
  int clamped = std::clamp(dutyCycle, 0, kMaxDutyCycle);
  if (!vmx.io.PWMGenerator_SetDutyCycle(
          resource, static_cast<VMXResourcePortIndex>(portIndex),
          static_cast<uint16_t>(clamped), &error)) {
    vmxpi::LogError("PWM SetDutyCycle", error);
  }
}

int GetDutyCycle(VMXPi& vmx, VMXResourceHandle resource, int portIndex) {
  uint16_t dutyCycle = 0;
  VMXErrorCode error = 0;
  if (!vmx.io.PWMGenerator_GetDutyCycle(
          resource, static_cast<VMXResourcePortIndex>(portIndex), &dutyCycle,
          &error)) {
    vmxpi::LogError("PWM GetDutyCycle", error);
    return -1;
  }
  return static_cast<int>(dutyCycle);
}

}  // namespace

VMXPiPWM::VMXPiPWM(int channel)
    : m_channel{channel},
      m_vmx{vmxpi::GetSharedVMXPi()},
      m_resource{CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                            INVALID_VMX_RESOURCE_INDEX)} {
  if (!m_vmx || !m_vmx->IsOpen()) {
    return;
  }
  VMXChannelCapability capability = VMXChannelCapability::PWMGeneratorOutput;
  if (!m_vmx->io.ChannelSupportsCapability(
          static_cast<VMXChannelIndex>(m_channel),
          VMXChannelCapability::PWMGeneratorOutput)) {
    if (m_vmx->io.ChannelSupportsCapability(
            static_cast<VMXChannelIndex>(m_channel),
            VMXChannelCapability::PWMGeneratorOutput2)) {
      capability = VMXChannelCapability::PWMGeneratorOutput2;
      m_portIndex = 1;
    }
  }
  VMXErrorCode error = 0;
  PWMGeneratorConfig config(kPwmFrequencyHz);
  config.SetMaxDutyCycleValue(static_cast<uint16_t>(kMaxDutyCycle));
  if (!m_vmx->io.ActivateSinglechannelResource(
          VMXChannelInfo(static_cast<VMXChannelIndex>(m_channel), capability),
          &config, m_resource, &error)) {
    vmxpi::LogError("PWM activation", error);
  }
}

VMXPiPWM::~VMXPiPWM() {
  if (m_vmx && m_vmx->IsOpen() && !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    VMXErrorCode error = 0;
    m_vmx->io.DeallocateResource(m_resource, &error);
  }
}

void VMXPiPWM::SetSpeed(double speed) {
  speed = std::clamp(speed, -1.0, 1.0);
  int dutyCycle = static_cast<int>(std::lround(1500.0 + speed * 500.0));
  m_speed = speed;
  m_pulseTimeMicroseconds = dutyCycle;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    SetDutyCycle(*m_vmx, m_resource, m_portIndex, dutyCycle);
  }
}

double VMXPiPWM::GetSpeed() const {
  int dutyCycle = -1;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    dutyCycle = GetDutyCycle(*m_vmx, m_resource, m_portIndex);
  }
  if (dutyCycle <= 0) {
    return 0.0;
  }
  return std::clamp((static_cast<double>(dutyCycle) - 1500.0) / 500.0, -1.0,
                    1.0);
}

void VMXPiPWM::SetPosition(double position) {
  position = std::clamp(position, 0.0, 1.0);
  int dutyCycle = static_cast<int>(std::lround(1000.0 + position * 1000.0));
  m_position = position;
  m_pulseTimeMicroseconds = dutyCycle;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    SetDutyCycle(*m_vmx, m_resource, m_portIndex, dutyCycle);
  }
}

double VMXPiPWM::GetPosition() const {
  int dutyCycle = -1;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    dutyCycle = GetDutyCycle(*m_vmx, m_resource, m_portIndex);
  }
  if (dutyCycle <= 0) {
    return 0.5;
  }
  return std::clamp((static_cast<double>(dutyCycle) - 1000.0) / 1000.0, 0.0,
                    1.0);
}

void VMXPiPWM::SetPulseTimeMicroseconds(int microseconds) {
  microseconds = std::clamp(microseconds, 0, kMaxDutyCycle);
  m_pulseTimeMicroseconds = microseconds;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    SetDutyCycle(*m_vmx, m_resource, m_portIndex, microseconds);
  }
}

int VMXPiPWM::GetPulseTimeMicroseconds() const {
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    int dutyCycle = GetDutyCycle(*m_vmx, m_resource, m_portIndex);
    if (dutyCycle >= 0) {
      return dutyCycle;
    }
  }
  return m_pulseTimeMicroseconds;
}

void VMXPiPWM::SetDisabled() {
  m_speed = 0.0;
  m_pulseTimeMicroseconds = 0;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    SetDutyCycle(*m_vmx, m_resource, m_portIndex, 0);
  }
}

void VMXPiPWM::SetZeroLatch() {}

void VMXPiPWM::SetAlwaysHighMode() {
  m_pulseTimeMicroseconds = kMaxDutyCycle;
  if (m_vmx && m_vmx->IsOpen() &&
      !INVALID_VMX_RESOURCE_HANDLE(m_resource)) {
    SetDutyCycle(*m_vmx, m_resource, m_portIndex, kMaxDutyCycle);
  }
}

int VMXPiPWM::GetChannel() const {
  return m_channel;
}

}  // namespace frc
