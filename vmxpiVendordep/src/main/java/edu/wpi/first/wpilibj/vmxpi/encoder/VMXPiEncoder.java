// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.encoder;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.EncoderConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiEncoder driver for quadrature encoders on VMXPi. */
public class VMXPiEncoder implements AutoCloseable {
  private final int m_aChannel;
  private final int m_bChannel;
  private boolean m_reverseDirection;
  private double m_distancePerPulse = 1.0;
  private double m_minRate = 0.0;
  private final VMXPi m_vmx;
  private int m_resource = -1;

  public VMXPiEncoder(int aChannel, int bChannel) {
    this(aChannel, bChannel, false);
  }

  public VMXPiEncoder(int aChannel, int bChannel, boolean reverseDirection) {
    m_aChannel = aChannel;
    m_bChannel = bChannel;
    m_reverseDirection = reverseDirection;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    EncoderConfig config = new EncoderConfig(EncoderConfig.EncoderEdge.x4);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateDualchannelResource(
        new VMXChannelInfo((short) m_aChannel, VMXChannelCapability.EncoderAInput),
        new VMXChannelInfo((short) m_bChannel, VMXChannelCapability.EncoderBInput),
        config, handle, error)) {
      m_resource = Short.toUnsignedInt(handle[0]);
    }
  }

  public int get() {
    int[] count = new int[1];
    if (m_resource >= 0) {
      m_vmx.getIO().Encoder_GetCount(m_resource, count, new int[1]);
    }
    return m_reverseDirection ? -count[0] : count[0];
  }

  public int getRaw() {
    return get();
  }

  public void reset() {
    if (m_resource >= 0) {
      m_vmx.getIO().Encoder_Reset(m_resource, new int[1]);
    }
  }

  public double getDistance() {
    return (double) get() * m_distancePerPulse;
  }

  public double getRate() {
    if (m_resource < 0) {
      return 0.0;
    }
    short[] periodUs = new short[1];
    if (!m_vmx.getIO().Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs, new int[1])) {
      return 0.0;
    }
    int period = Short.toUnsignedInt(periodUs[0]);
    if (period == 0) {
      return 0.0;
    }
    return m_distancePerPulse / (2.0 * (double) period * 1.0e-6);
  }

  public boolean getStopped() {
    if (m_resource < 0) {
      return true;
    }
    short[] periodUs = new short[1];
    if (!m_vmx.getIO().Encoder_GetLastPulsePeriodMicroseconds(m_resource, periodUs, new int[1])) {
      return true;
    }
    int period = Short.toUnsignedInt(periodUs[0]);
    if (period == 0) {
      return true;
    }
    if (m_minRate <= 0.0) {
      return false;
    }
    return (double) period > 1000000.0 / m_minRate;
  }

  public boolean getDirection() {
    int[] direction = new int[1];
    if (m_resource >= 0) {
      m_vmx.getIO().Encoder_GetDirection(m_resource, direction, new int[1]);
    }
    boolean forward = direction[0] == VMXIO.EncoderDirection.EncoderForward.swigValue();
    return m_reverseDirection ? !forward : forward;
  }

  public void setDistancePerPulse(double distancePerPulse) {
    m_distancePerPulse = distancePerPulse;
  }

  public double getDistancePerPulse() {
    return m_distancePerPulse;
  }

  public void setReverseDirection(boolean reverseDirection) {
    m_reverseDirection = reverseDirection;
  }

  public void setMinRate(double minRate) {
    m_minRate = minRate;
  }

  @Override
  public void close() {
    if (m_resource >= 0) {
      m_vmx.getIO().DeallocateResource(m_resource, new int[1]);
      m_resource = -1;
    }
  }
}
