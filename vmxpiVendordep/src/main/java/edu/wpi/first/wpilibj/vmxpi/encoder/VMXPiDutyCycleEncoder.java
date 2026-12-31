// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.encoder;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.InputCaptureConfig;
import com.kauailabs.vmx.PWMCaptureConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiDutyCycleEncoder driver for duty cycle/PWM encoders on VMXPi. */
public class VMXPiDutyCycleEncoder implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private double m_fullRange = 1.0;
  private double m_expectedZero = 0.0;
  private int m_frequencyThreshold = 100;
  private double m_sensorMin = 0.0;
  private double m_sensorMax = 1.0;
  private double m_assumedFrequency = 0.0;
  private boolean m_inverted = false;

  public VMXPiDutyCycleEncoder(int channel) {
    this(channel, 1.0, 0.0);
  }

  public VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero) {
    m_channel = channel;
    m_fullRange = fullRange;
    m_expectedZero = expectedZero;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    PWMCaptureConfig config =
        new PWMCaptureConfig(1, PWMCaptureConfig.PWMCaptureTimeout.x2);
    config.SetVirtualCounterMode(
        InputCaptureConfig.VirtualCounterMode.VC_MODE_DUTYCYCLE_ENCODER);
    config.SetVirtualCounterSource(
        InputCaptureConfig.VirtualCounterSource.VC_SOURCE_CH2);
    config.SetVirtualCounterDutyCycleEncoderLowTicks(256);
    config.SetVirtualCounterDutyCycleEncoderHighTicks(784);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateSinglechannelResource(
        new VMXChannelInfo((short) m_channel, VMXChannelCapability.PWMCaptureInput),
        config, handle, error)) {
      m_resource = Short.toUnsignedInt(handle[0]);
    }
  }

  public double get() {
    if (m_resource < 0) {
      return 0.0;
    }
    long[] chan1 = new long[1];
    long[] chan2 = new long[1];
    if (!m_vmx.getIO().InputCapture_GetChannelCounts(m_resource, chan1, chan2, new int[1])) {
      return 0.0;
    }
    double chan1Counts = chan1[0] & 0xFFFFFFFFL;
    double chan2Counts = chan2[0] & 0xFFFFFFFFL;
    double position = 0.0;
    if (chan1Counts > 7.0 && chan2Counts <= chan1Counts) {
      double degrees = (chan2Counts * 360.0) / (chan1Counts - 7.0);
      double cycleToRemove = (7.0 * 360.0) / chan1Counts;
      degrees -= cycleToRemove;
      double maxDegrees = (4095.0 * 360.0) / chan1Counts;
      degrees = Math.max(0.0, Math.min(degrees, maxDegrees));
      position = degrees / 360.0;
    }
    if (m_sensorMax > m_sensorMin) {
      position =
          (Math.max(m_sensorMin, Math.min(position, m_sensorMax)) - m_sensorMin)
              / (m_sensorMax - m_sensorMin);
    }
    position = position * m_fullRange - m_expectedZero;
    double result = 0.0;
    if (m_fullRange > 0.0) {
      result = position % m_fullRange;
      if (result < 0.0) {
        result += m_fullRange;
      }
    }
    if (m_inverted) {
      result = m_fullRange - result;
    }
    return result;
  }

  public int getFrequency() {
    if (m_resource < 0) {
      return 0;
    }
    long[] frequencyUs = new long[1];
    long[] dutyCycleUs = new long[1];
    if (!m_vmx.getIO().PWMCapture_GetCount(m_resource, frequencyUs, dutyCycleUs, new int[1])) {
      return 0;
    }
    long period = frequencyUs[0] & 0xFFFFFFFFL;
    if (period == 0) {
      return 0;
    }
    return (int) Math.round(1000000.0 / (double) period);
  }

  public boolean isConnected() {
    return getFrequency() > m_frequencyThreshold;
  }

  public void setConnectedFrequencyThreshold(int frequency) {
    m_frequencyThreshold = Math.max(0, frequency);
  }

  public void setDutyCycleRange(double min, double max) {
    m_sensorMin = Math.max(0.0, Math.min(min, 1.0));
    m_sensorMax = Math.max(0.0, Math.min(max, 1.0));
  }

  public void setAssumedFrequency(double frequencyHz) {
    m_assumedFrequency = frequencyHz;
  }

  public void setInverted(boolean inverted) {
    m_inverted = inverted;
  }

  public int getSourceChannel() {
    return m_channel;
  }

  @Override
  public void close() {
    if (m_resource >= 0) {
      m_vmx.getIO().DeallocateResource(m_resource, new int[1]);
      m_resource = -1;
    }
  }
}
