// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiDigitalOutput driver skeleton for VMXPi. */
public class VMXPiDigitalOutput implements AutoCloseable {
  private final int m_channel;

  /** Creates a new VMXPiDigitalOutput. */
  public VMXPiDigitalOutput(int channel) {
    m_channel = channel;
  }

  public void set(boolean value) {
    throw new UnsupportedOperationException("VMXPiDigitalOutput.set not implemented");
  }

  public boolean get() {
    throw new UnsupportedOperationException("VMXPiDigitalOutput.get not implemented");
  }

  public void toggle() {
    throw new UnsupportedOperationException("VMXPiDigitalOutput.toggle not implemented");
  }

  public int getChannel() {
    throw new UnsupportedOperationException("VMXPiDigitalOutput.getChannel not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
