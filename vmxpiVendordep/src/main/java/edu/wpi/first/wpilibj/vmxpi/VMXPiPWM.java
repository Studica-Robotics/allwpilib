// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiPWM driver skeleton for VMXPi. */
public class VMXPiPWM implements AutoCloseable {
  private final int m_channel;

  /** Creates a new VMXPiPWM. */
  public VMXPiPWM(int channel) {
    m_channel = channel;
  }

  public void setSpeed(double speed) {
    throw new UnsupportedOperationException("VMXPiPWM.setSpeed not implemented");
  }

  public double getSpeed() {
    throw new UnsupportedOperationException("VMXPiPWM.getSpeed not implemented");
  }

  public void setPosition(double position) {
    throw new UnsupportedOperationException("VMXPiPWM.setPosition not implemented");
  }

  public double getPosition() {
    throw new UnsupportedOperationException("VMXPiPWM.getPosition not implemented");
  }

  public void setPulseTimeMicroseconds(int microseconds) {
    throw new UnsupportedOperationException("VMXPiPWM.setPulseTimeMicroseconds not implemented");
  }

  public int getPulseTimeMicroseconds() {
    throw new UnsupportedOperationException("VMXPiPWM.getPulseTimeMicroseconds not implemented");
  }

  public void setDisabled() {
    throw new UnsupportedOperationException("VMXPiPWM.setDisabled not implemented");
  }

  public void setZeroLatch() {
    throw new UnsupportedOperationException("VMXPiPWM.setZeroLatch not implemented");
  }

  public void setAlwaysHighMode() {
    throw new UnsupportedOperationException("VMXPiPWM.setAlwaysHighMode not implemented");
  }

  public int getChannel() {
    throw new UnsupportedOperationException("VMXPiPWM.getChannel not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
