// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiDutyCycleEncoder driver skeleton for VMXPi. */
public class VMXPiDutyCycleEncoder implements AutoCloseable {
  private final int m_channel;
  private double m_fullRange = 1.0;
  private double m_expectedZero;

  /** Creates a new VMXPiDutyCycleEncoder. */
  public VMXPiDutyCycleEncoder(int channel) {
    m_channel = channel;
  }

  public VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero) {
    m_channel = channel;
    m_fullRange = fullRange;
    m_expectedZero = expectedZero;
  }

  public double get() {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.get not implemented");
  }

  public int getFrequency() {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.getFrequency not implemented");
  }

  public boolean isConnected() {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.isConnected not implemented");
  }

  public void setConnectedFrequencyThreshold(int frequency) {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.setConnectedFrequencyThreshold not implemented");
  }

  public void setDutyCycleRange(double min, double max) {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.setDutyCycleRange not implemented");
  }

  public void setAssumedFrequency(double frequencyHz) {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.setAssumedFrequency not implemented");
  }

  public void setInverted(boolean inverted) {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.setInverted not implemented");
  }

  public int getSourceChannel() {
    throw new UnsupportedOperationException("VMXPiDutyCycleEncoder.getSourceChannel not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
