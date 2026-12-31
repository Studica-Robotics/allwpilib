// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.pwm;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.util.sendable.SendableRegistry;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;

/**
 * A general use PWM motor controller backed by a VMXPi PWM generator output.
 *
 * <p>Unlike a RoboRIO PWM controller this class talks to the VMXPi hardware through {@link
 * VMXPiPWM}; it never touches the WPILib HAL PWM channels.
 */
public class VMXPiMotor implements MotorController, Sendable, AutoCloseable {
  private final VMXPiPWM m_pwm;
  private boolean m_inverted;

  /**
   * Constructor.
   *
   * @param channel The VMXPi PWM channel that the motor controller is attached to.
   */
  @SuppressWarnings("this-escape")
  public VMXPiMotor(final int channel) {
    m_pwm = new VMXPiPWM(channel);
    SendableRegistry.addLW(this, "VMXPi Motor", channel);
  }

  /** Performs the set operation. */
  @Override
  public void set(double speed) {
    m_pwm.setSpeed(m_inverted ? -speed : speed);
  }

  /** Performs the get operation. */
  @Override
  public double get() {
    return m_pwm.getSpeed() * (m_inverted ? -1.0 : 1.0);
  }

  /** Sets the inverted. */
  @Override
  public void setInverted(boolean isInverted) {
    m_inverted = isInverted;
  }

  /** Returns the inverted. */
  @Override
  public boolean getInverted() {
    return m_inverted;
  }

  /** Performs the disable operation. */
  @Override
  public void disable() {
    m_pwm.setDisabled();
  }

  /** Stops the motor. */
  @Override
  public void stopMotor() {
    m_pwm.setDisabled();
  }

  /** Returns the channel. */
  public int getChannel() {
    return m_pwm.getChannel();
  }

  /** Performs the init sendable operation. */
  @Override
  public void initSendable(SendableBuilder builder) {
    builder.setSmartDashboardType("Motor Controller");
    builder.setActuator(true);
    builder.setSafeState(this::disable);
    builder.addDoubleProperty("Value", this::get, this::set);
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    SendableRegistry.remove(this);
    m_pwm.close();
  }
}
