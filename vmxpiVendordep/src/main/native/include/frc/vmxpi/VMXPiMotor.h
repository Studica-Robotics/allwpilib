// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/motorcontrol/PWMMotorController.h>

namespace frc {

/**
 * @defgroup vmxpi_api VMXPi Hardware API
 * @{
 */

/**
 * VMXPiMotor
 *
 * A general use PWM motor controller representing the motors on a VMXPi robot
 */
class VMXPiMotor : public PWMMotorController {
 public:
  /**
   * Constructor for a VMXPiMotor.
   *
   * @param channel The PWM channel that the VMXPiMotor is attached to.
   *                0 is left, 1 is right
   */
  explicit VMXPiMotor(int channel);

  VMXPiMotor(VMXPiMotor&&) = default;
  VMXPiMotor& operator=(VMXPiMotor&&) = default;
};

/** @} */

}  // namespace frc
