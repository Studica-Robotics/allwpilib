// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <memory>

#include <VMXPi.h>

namespace frc::vmxpi {

/// Returns the process-wide VMXPi instance.
std::shared_ptr<VMXPi> GetSharedVMXPi();

/// Returns the process-wide I2C resource handle.
VMXResourceHandle GetSharedI2CResource();

/// Returns the process-wide CAN receive stream handle.
VMXCANReceiveStreamHandle GetSharedCANReceiveStream();

/// Logs a VMX error to stderr.
void LogError(const char* context, VMXErrorCode error);

}  // namespace frc::vmxpi
