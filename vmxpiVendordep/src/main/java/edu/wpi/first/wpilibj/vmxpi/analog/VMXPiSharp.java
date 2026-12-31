// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.analog;

/** VMXPiSharp driver for Sharp analog distance sensors on VMXPi. */
public class VMXPiSharp implements AutoCloseable {
  private final VMXPiAnalogInput m_analogInput;

  /** Creates a new {@link VMXPiSharp} instance. */
  public VMXPiSharp(int channel) {
    m_analogInput = new VMXPiAnalogInput(channel);
  }

  /** Returns the voltage. */
  public double getVoltage() {
    return m_analogInput.getAverageVoltage();
  }

  /** Returns the distance. */
  public double getDistance() {
    double voltage = getVoltage();
    if (voltage <= 0.0) {
      return -1.0;
    }
    return Math.pow(voltage, -1.2045) * 27.726;
  }

  /** Returns the channel. */
  public int getChannel() {
    return m_analogInput.getChannel();
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    m_analogInput.close();
  }
}
