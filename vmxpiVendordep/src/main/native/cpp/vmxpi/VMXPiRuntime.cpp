// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/detail/VMXPiRuntime.h>

#include <cstdio>
#include <mutex>

#include <VMXErrors.h>
#include <VMXResourceConfig.h>

namespace frc::vmxpi {

std::recursive_mutex& GetLock() {
  static std::recursive_mutex lock;
  return lock;
}

std::shared_ptr<VMXPi> GetSharedVMXPi() {
  static std::shared_ptr<VMXPi> instance =
      std::make_shared<VMXPi>(true, 50);
  return instance;
}

VMXResourceHandle GetSharedI2CResource() {
  std::lock_guard<std::recursive_mutex> lock{GetLock()};
  static std::once_flag initFlag;
  static VMXResourceHandle handle =
      CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                 INVALID_VMX_RESOURCE_INDEX);
  std::call_once(initFlag, [] {
    auto vmx = GetSharedVMXPi();
    if (!vmx->IsOpen()) {
      return;
    }
    VMXErrorCode error = 0;
    VMXChannelInfo sda(vmx->io.GetSoleChannelIndex(VMXChannelCapability::I2C_SDA),
                       VMXChannelCapability::I2C_SDA);
    VMXChannelInfo scl(vmx->io.GetSoleChannelIndex(VMXChannelCapability::I2C_SCL),
                       VMXChannelCapability::I2C_SCL);
    I2CConfig config;
    if (!vmx->io.ActivateDualchannelResource(sda, scl, &config, handle,
                                             &error)) {
      LogError("I2C resource activation", error);
      handle = CREATE_VMX_RESOURCE_HANDLE(VMXResourceType::Undefined,
                                          INVALID_VMX_RESOURCE_INDEX);
    }
  });
  return handle;
}

VMXCANReceiveStreamHandle GetSharedCANReceiveStream() {
  std::lock_guard<std::recursive_mutex> lock{GetLock()};
  static std::once_flag initFlag;
  static VMXCANReceiveStreamHandle handle = 0;
  static bool initialized = false;
  std::call_once(initFlag, [] {
    auto vmx = GetSharedVMXPi();
    if (!vmx->IsOpen()) {
      return;
    }
    VMXErrorCode error = 0;
    if (!vmx->can.OpenReceiveStream(handle, 0, 0, 100, &error)) {
      LogError("CAN receive stream open", error);
      return;
    }
    if (!vmx->can.EnableReceiveStreamBlackboard(handle, true, &error)) {
      LogError("CAN receive stream blackboard enable", error);
      return;
    }
    if (!vmx->can.SetMode(VMXCAN::VMXCAN_NORMAL, &error)) {
      LogError("CAN mode normal", error);
    }
    initialized = true;
  });
  return initialized ? handle : 0;
}

void LogError(const char* context, VMXErrorCode error) {
  std::fprintf(stderr, "VMXPi %s: %s (%d)\n", context,
               GetVMXErrorString(error), static_cast<int>(error));
}

void LogMessage(const char* context, const char* message) {
  std::fprintf(stderr, "VMXPi %s: %s\n", context, message);
}

}  // namespace frc::vmxpi
