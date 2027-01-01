// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.encoder;

import com.studica.vmx.EncoderConfig;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiEncoder driver for quadrature encoders on VMXPi. */
public class VMXPiEncoder implements AutoCloseable {
  private final int m_aChannel;
  private final int m_bChannel;
  private volatile boolean m_reverseDirection;
  private volatile double m_distancePerPulse = 1.0;
  private volatile double m_minRate;
  private final VMXPi m_vmx;
  private int m_resource = -1;

  /** Creates a new {@link VMXPiEncoder} instance. */
  public VMXPiEncoder(int aChannel, int bChannel) {
    this(aChannel, bChannel, false);
  }

  /** Creates a new {@link VMXPiEncoder} instance. */
  public VMXPiEncoder(int aChannel, int bChannel, boolean reverseDirection) {
    m_aChannel = aChannel;
    m_bChannel = bChannel;
    m_reverseDirection = reverseDirection;
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      VMXIO io = m_vmx.getIO();
      EncoderConfig config = new EncoderConfig(EncoderConfig.EncoderEdge.x4);
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateDualchannelResource(
          new VMXChannelInfo((short) m_aChannel, VMXChannelCapability.EncoderAInput),
          new VMXChannelInfo((short) m_bChannel, VMXChannelCapability.EncoderBInput),
          config,
          handle,
          error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("Encoder activation", error[0]);
      }
    }
  }

  /** Performs the get operation. */
  public int get() {
    int[] count = new int[1];
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().Encoder_GetCount(m_resource, count, error)) {
          VMXPiRuntime.logError("Encoder get", error[0]);
        }
      }
    }
    return m_reverseDirection ? -count[0] : count[0];
  }

  /** Returns the raw. */
  public int getRaw() {
    return get();
  }

  /** Performs the reset operation. */
  public void reset() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().Encoder_Reset(m_resource, error)) {
          VMXPiRuntime.logError("Encoder reset", error[0]);
        }
      }
    }
  }

  /** Returns the distance. */
  public double getDistance() {
    return get() * m_distancePerPulse;
  }

  /** Returns the rate. */
  public double getRate() {
    int period;
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource < 0) {
        return 0.0;
      }
      int[] periodUs = new int[1];
      int[] error = new int[1];
      if (!m_vmx.getIO().Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs, error)) {
        VMXPiRuntime.logError("Encoder getRate", error[0]);
        return 0.0;
      }
      period = periodUs[0] & 0xFFFF;
    }
    if (period == 0) {
      return 0.0;
    }
    return m_distancePerPulse / (period * 1.0e-6);
  }

  /** Returns the stopped. */
  public boolean getStopped() {
    int period;
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource < 0) {
        return true;
      }
      int[] periodUs = new int[1];
      int[] error = new int[1];
      if (!m_vmx.getIO().Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs, error)) {
        return true;
      }
      period = periodUs[0] & 0xFFFF;
    }
    if (period == 0) {
      return true;
    }
    if (m_minRate <= 0.0) {
      return false;
    }
    double rate = m_distancePerPulse / (period * 1.0e-6);
    return Math.abs(rate) < m_minRate;
  }

  /** Returns the direction. */
  public boolean getDirection() {
    int direction = 0;
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        int read = m_vmx.getIO().Encoder_GetDirectionInt(m_resource, error);
        if (read >= 0) {
          direction = read;
        } else {
          VMXPiRuntime.logError("Encoder getDirection", error[0]);
        }
      }
    }
    boolean forward = direction == 0;
    return m_reverseDirection ? !forward : forward;
  }

  /** Sets the distance per pulse. */
  public void setDistancePerPulse(double distancePerPulse) {
    m_distancePerPulse = distancePerPulse;
  }

  /** Returns the distance per pulse. */
  public double getDistancePerPulse() {
    return m_distancePerPulse;
  }

  /** Sets the reverse direction. */
  public void setReverseDirection(boolean reverseDirection) {
    m_reverseDirection = reverseDirection;
  }

  /** Sets the min rate. */
  public void setMinRate(double minRate) {
    m_minRate = minRate;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("Encoder deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
