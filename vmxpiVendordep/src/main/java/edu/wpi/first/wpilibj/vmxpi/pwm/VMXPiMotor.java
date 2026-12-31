// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.pwm;

import edu.wpi.first.wpilibj.PWM;
import edu.wpi.first.wpilibj.motorcontrol.PWMMotorController;

/**
 * VMXPiMotor.
 *
 * <p>A general use PWM motor controller representing the motors on a VMXPi robot
 */
public class VMXPiMotor extends PWMMotorController {
  /** Common initialization code called by all constructors. */
  protected final void initVMXPiMotor() {
    m_pwm.setPeriodMultiplier(PWM.PeriodMultiplier.k1X);
    m_pwm.setSpeed(0.0);
    m_pwm.setZeroLatch();
  }

  /**
   * Constructor.
   *
   * @param channel The PWM channel that the VMXPiMotor is attached to. 0 is the left motor, 1 is the
   *     right.
   */
  public VMXPiMotor(final int channel) {
    super("VMXPi Motor", channel);
    initVMXPiMotor();
  }
}
