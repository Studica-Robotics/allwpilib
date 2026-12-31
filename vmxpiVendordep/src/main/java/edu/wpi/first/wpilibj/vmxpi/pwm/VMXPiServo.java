// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.pwm;

/** VMXPiServo driver for hobby servos connected to VMXPi PWM outputs. */
public class VMXPiServo implements AutoCloseable {
  private final VMXPiPWM m_pwm;

  public VMXPiServo(int channel) {
    m_pwm = new VMXPiPWM(channel);
  }

  public void set(double value) {
    m_pwm.setPosition(Math.max(0.0, Math.min(value, 1.0)));
  }

  public void setOffline() {
    m_pwm.setDisabled();
  }

  public double get() {
    return m_pwm.getPosition();
  }

  public void setAngle(double angle) {
    set(angle / 180.0);
  }

  public double getAngle() {
    return get() * 180.0;
  }

  public int getChannel() {
    return m_pwm.getChannel();
  }

  @Override
  public void close() {
    m_pwm.close();
  }
}
