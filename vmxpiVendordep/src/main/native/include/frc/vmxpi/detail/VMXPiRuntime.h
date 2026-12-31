// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <memory>
#include <mutex>

#include <VMXPi.h>

namespace frc::vmxpi {

/// Returns the process-wide VMXPi instance.
std::shared_ptr<VMXPi> GetSharedVMXPi();

/// Returns the process-wide I2C resource handle.
VMXResourceHandle GetSharedI2CResource();

/// Returns the process-wide CAN receive stream handle.
VMXCANReceiveStreamHandle GetSharedCANReceiveStream();

/// Returns the lock guarding all VMXPi SDK access.
std::recursive_mutex& GetLock();

/// Logs a VMX error to stderr.
void LogError(const char* context, VMXErrorCode error);

/// Logs a plain diagnostic message to stderr.
void LogMessage(const char* context, const char* message);

}  // namespace frc::vmxpi
