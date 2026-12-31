// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.analog;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.AccumulatorConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiAnalogInput driver for VMXPi analog input channels. */
public class VMXPiAnalogInput implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private int m_averageBits = 9;
  private int m_oversampleBits = 0;

  public VMXPiAnalogInput(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    AccumulatorConfig config = new AccumulatorConfig();
    config.SetNumAverageBits((short) m_averageBits);
    config.SetNumOversampleBits((short) m_oversampleBits);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateSinglechannelResource(
        new VMXChannelInfo((short) m_channel, VMXChannelCapability.AccumulatorInput),
        config, handle, error)) {
      m_resource = Short.toUnsignedInt(handle[0]);
    }
  }

  public int getValue() {
    long[] value = new long[1];
    if (m_resource >= 0) {
      m_vmx.getIO().Accumulator_GetInstantaneousValue(m_resource, value, new int[1]);
    }
    return (int) value[0];
  }

  public int getAverageValue() {
    long[] value = new long[1];
    if (m_resource >= 0) {
      m_vmx.getIO().Accumulator_GetAverageValue(m_resource, value, new int[1]);
    }
    return (int) value[0];
  }

  public double getVoltage() {
    long[] raw = new long[1];
    float[] fullScale = {5.0f};
    if (m_resource >= 0) {
      VMXIO io = m_vmx.getIO();
      int[] error = new int[1];
      io.Accumulator_GetInstantaneousValue(m_resource, raw, error);
      io.Accumulator_GetFullScaleVoltage(fullScale, error);
    }
    return (double) raw[0] * (double) fullScale[0] / 4095.0;
  }

  public double getAverageVoltage() {
    float[] voltage = new float[1];
    if (m_resource >= 0) {
      m_vmx.getIO().Accumulator_GetAverageVoltage(m_resource, voltage, new int[1]);
    }
    return voltage[0];
  }

  public int getChannel() {
    return m_channel;
  }

  public void setAverageBits(int bits) {
    m_averageBits = bits;
  }

  public int getAverageBits() {
    return m_averageBits;
  }

  public void setOversampleBits(int bits) {
    m_oversampleBits = bits;
  }

  public int getOversampleBits() {
    return m_oversampleBits;
  }

  @Override
  public void close() {
    if (m_resource >= 0) {
      m_vmx.getIO().DeallocateResource(m_resource, new int[1]);
      m_resource = -1;
    }
  }
}
