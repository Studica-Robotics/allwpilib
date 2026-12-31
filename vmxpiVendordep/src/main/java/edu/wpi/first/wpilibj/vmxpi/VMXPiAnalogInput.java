// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiAnalogInput driver skeleton for VMXPi. */
public class VMXPiAnalogInput implements AutoCloseable {
  private final int m_channel;

  /** Creates a new VMXPiAnalogInput. */
  public VMXPiAnalogInput(int channel) {
    m_channel = channel;
  }

  public int getValue() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getValue not implemented");
  }

  public int getAverageValue() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getAverageValue not implemented");
  }

  public double getVoltage() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getVoltage not implemented");
  }

  public double getAverageVoltage() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getAverageVoltage not implemented");
  }

  public int getChannel() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getChannel not implemented");
  }

  public void setAverageBits(int bits) {
    throw new UnsupportedOperationException("VMXPiAnalogInput.setAverageBits not implemented");
  }

  public int getAverageBits() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getAverageBits not implemented");
  }

  public void setOversampleBits(int bits) {
    throw new UnsupportedOperationException("VMXPiAnalogInput.setOversampleBits not implemented");
  }

  public int getOversampleBits() {
    throw new UnsupportedOperationException("VMXPiAnalogInput.getOversampleBits not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
