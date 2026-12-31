// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiEncoder driver skeleton for VMXPi. */
public class VMXPiEncoder implements AutoCloseable {
  private final int m_aChannel;
  private final int m_bChannel;
  private boolean m_reverseDirection;

  /** Creates a new VMXPiEncoder. */
  public VMXPiEncoder(int aChannel, int bChannel) {
    this(aChannel, bChannel, false);
  }

  public VMXPiEncoder(int aChannel, int bChannel, boolean reverseDirection) {
    m_aChannel = aChannel;
    m_bChannel = bChannel;
    m_reverseDirection = reverseDirection;
  }

  public int get() {
    throw new UnsupportedOperationException("VMXPiEncoder.get not implemented");
  }

  public int getRaw() {
    throw new UnsupportedOperationException("VMXPiEncoder.getRaw not implemented");
  }

  public void reset() {
    throw new UnsupportedOperationException("VMXPiEncoder.reset not implemented");
  }

  public double getDistance() {
    throw new UnsupportedOperationException("VMXPiEncoder.getDistance not implemented");
  }

  public double getRate() {
    throw new UnsupportedOperationException("VMXPiEncoder.getRate not implemented");
  }

  public boolean getStopped() {
    throw new UnsupportedOperationException("VMXPiEncoder.getStopped not implemented");
  }

  public boolean getDirection() {
    throw new UnsupportedOperationException("VMXPiEncoder.getDirection not implemented");
  }

  public void setDistancePerPulse(double distancePerPulse) {
    throw new UnsupportedOperationException("VMXPiEncoder.setDistancePerPulse not implemented");
  }

  public double getDistancePerPulse() {
    throw new UnsupportedOperationException("VMXPiEncoder.getDistancePerPulse not implemented");
  }

  public void setReverseDirection(boolean reverseDirection) {
    throw new UnsupportedOperationException("VMXPiEncoder.setReverseDirection not implemented");
  }

  public void setMinRate(double minRate) {
    throw new UnsupportedOperationException("VMXPiEncoder.setMinRate not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
