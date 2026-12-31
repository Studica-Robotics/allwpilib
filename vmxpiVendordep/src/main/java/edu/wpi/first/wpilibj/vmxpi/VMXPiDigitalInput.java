// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiDigitalInput driver skeleton for VMXPi. */
public class VMXPiDigitalInput implements AutoCloseable {
  private final int m_channel;

  /** Creates a new VMXPiDigitalInput. */
  public VMXPiDigitalInput(int channel) {
    m_channel = channel;
  }

  public boolean get() {
    throw new UnsupportedOperationException("VMXPiDigitalInput.get not implemented");
  }

  public int getChannel() {
    throw new UnsupportedOperationException("VMXPiDigitalInput.getChannel not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
