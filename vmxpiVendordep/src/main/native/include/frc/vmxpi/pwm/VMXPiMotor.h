// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/motorcontrol/MotorController.h>
#include <frc/vmxpi/pwm/VMXPiPWM.h>
#include <units/voltage.h>

namespace frc {

/**
 * @defgroup vmxpi_api VMXPi Hardware API
 * @{
 */

/**
 * VMXPiMotor
 *
 * A general use PWM motor controller representing the motors on a VMXPi robot.
 * Unlike the RoboRIO PWM motor controller, this drives the VMXPi PWM generator
 * outputs directly through the VMXPi SDK.
 */
class VMXPiMotor : public MotorController {
 public:
  /**
   * Constructor for a VMXPiMotor.
   *
   * @param channel The PWM channel that the VMXPiMotor is attached to.
   *                0 is left, 1 is right
   */
  explicit VMXPiMotor(int channel);

  VMXPiMotor(const VMXPiMotor&) = delete;
  VMXPiMotor& operator=(const VMXPiMotor&) = delete;
  ~VMXPiMotor() override = default;

  void Set(double speed) override;
  void SetVoltage(units::volt_t output) override;
  double Get() const override;
  void SetInverted(bool isInverted) override;
  bool GetInverted() const override;
  void Disable() override;
  void StopMotor() override;
  int GetChannel() const;

 private:
  VMXPiPWM m_pwm;
  bool m_isInverted = false;
};

/** @} */

}  // namespace frc
