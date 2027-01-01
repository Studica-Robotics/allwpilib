// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <memory>
#include <mutex>

#include <VMXPi.h>

namespace frc::vmxpi {

/// Returns true when running in WPILib simulation. No VMXPi hardware is
/// touched in simulation.
bool IsSimulation();

/// Returns the process-wide VMXPi instance, or nullptr in simulation.
std::shared_ptr<VMXPi> GetSharedVMXPi();

/// Returns the process-wide I2C resource handle, or an invalid handle when
/// the VMXPi is unavailable (including simulation).
VMXResourceHandle GetSharedI2CResource();

/// Returns the process-wide CAN receive stream handle, or 0 when the VMXPi is
/// unavailable (including simulation).
VMXCANReceiveStreamHandle GetSharedCANReceiveStream();

/// Returns the lock guarding all VMXPi SDK access.
std::recursive_mutex& GetLock();

/// Reports a VMX error to the WPILib error reporter.
void LogError(const char* context, VMXErrorCode error);

/// Reports a VMX warning to the WPILib error reporter.
void LogMessage(const char* context, const char* message);

}  // namespace frc::vmxpi
