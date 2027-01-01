// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.analog;

import com.studica.vmx.AccumulatorConfig;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiAnalogInput driver for VMXPi analog input channels. */
public class VMXPiAnalogInput implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private volatile int m_averageBits = 9;
  private volatile int m_oversampleBits;

  /** Creates a new {@link VMXPiAnalogInput} instance. */
  public VMXPiAnalogInput(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    activateResource();
  }

  private void activateResource() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      VMXIO io = m_vmx.getIO();
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!io.DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("AnalogInput deallocate", error[0]);
        }
        m_resource = -1;
      }
      AccumulatorConfig config = new AccumulatorConfig();
      config.SetNumAverageBits((short) m_averageBits);
      config.SetNumOversampleBits((short) m_oversampleBits);
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_channel, VMXChannelCapability.AccumulatorInput),
          config,
          handle,
          error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("AnalogInput activation", error[0]);
      }
    }
  }

  /** Returns the value. */
  public int getValue() {
    long[] value = new long[1];
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().Accumulator_GetInstantaneousValue(m_resource, value, error)) {
          VMXPiRuntime.logError("AnalogInput getValue", error[0]);
        }
      }
    }
    return (int) value[0];
  }

  /** Returns the average value. */
  public int getAverageValue() {
    long[] value = new long[1];
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().Accumulator_GetAverageValue(m_resource, value, error)) {
          VMXPiRuntime.logError("AnalogInput getAverageValue", error[0]);
        }
      }
    }
    return (int) value[0];
  }

  /** Returns the voltage. */
  public double getVoltage() {
    long[] raw = new long[1];
    float[] fullScale = {5.0f};
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        VMXIO io = m_vmx.getIO();
        int[] error = new int[1];
        if (!io.Accumulator_GetInstantaneousValue(m_resource, raw, error)) {
          VMXPiRuntime.logError("AnalogInput getVoltage", error[0]);
        }
        if (!io.Accumulator_GetFullScaleVoltage(fullScale, error)) {
          VMXPiRuntime.logError("AnalogInput getFullScaleVoltage", error[0]);
        }
      }
    }
    return raw[0] * fullScale[0] / 4095.0;
  }

  /** Returns the average voltage. */
  public double getAverageVoltage() {
    float[] voltage = new float[1];
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().Accumulator_GetAverageVoltage(m_resource, voltage, error)) {
          VMXPiRuntime.logError("AnalogInput getAverageVoltage", error[0]);
        }
      }
    }
    return voltage[0];
  }

  /** Returns the channel. */
  public int getChannel() {
    return m_channel;
  }

  /** Sets the average bits. */
  public void setAverageBits(int bits) {
    m_averageBits = Math.max(0, Math.min(bits, 31));
    if (m_resource >= 0) {
      activateResource();
    }
  }

  /** Returns the average bits. */
  public int getAverageBits() {
    return m_averageBits;
  }

  /** Sets the oversample bits. */
  public void setOversampleBits(int bits) {
    m_oversampleBits = Math.max(0, Math.min(bits, 31));
    if (m_resource >= 0) {
      activateResource();
    }
  }

  /** Returns the oversample bits. */
  public int getOversampleBits() {
    return m_oversampleBits;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("AnalogInput deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
