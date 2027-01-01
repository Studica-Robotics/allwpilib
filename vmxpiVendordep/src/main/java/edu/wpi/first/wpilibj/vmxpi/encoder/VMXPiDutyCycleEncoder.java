// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.encoder;

import com.studica.vmx.InputCaptureConfig;
import com.studica.vmx.PWMCaptureConfig;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiDutyCycleEncoder driver for duty cycle/PWM encoders on VMXPi. */
public class VMXPiDutyCycleEncoder implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private double m_fullRange = 1.0;
  private double m_expectedZero;
  private volatile int m_frequencyThreshold = 100;
  private volatile double m_sensorMin;
  private volatile double m_sensorMax = 1.0;
  private volatile double m_assumedFrequency;
  private volatile boolean m_inverted;

  /** Creates a new {@link VMXPiDutyCycleEncoder} instance. */
  public VMXPiDutyCycleEncoder(int channel) {
    this(channel, 1.0, 0.0);
  }

  /** Creates a new {@link VMXPiDutyCycleEncoder} instance. */
  public VMXPiDutyCycleEncoder(int channel, double fullRange, double expectedZero) {
    m_channel = channel;
    m_fullRange = fullRange;
    m_expectedZero = expectedZero;
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      PWMCaptureConfig config = new PWMCaptureConfig(1, PWMCaptureConfig.PWMCaptureTimeout.x2);
      config.SetVirtualCounterMode(InputCaptureConfig.VirtualCounterMode.VC_MODE_DUTYCYCLE_ENCODER);
      config.SetVirtualCounterSource(InputCaptureConfig.VirtualCounterSource.VC_SOURCE_CH2);
      config.SetVirtualCounterDutyCycleEncoderLowTicks(256);
      config.SetVirtualCounterDutyCycleEncoderHighTicks(784);
      int[] handle = new int[1];
      int[] error = new int[1];
      VMXIO io = m_vmx.getIO();
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_channel, VMXChannelCapability.PWMCaptureInput),
          config,
          handle,
          error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("DutyCycleEncoder activation", error[0]);
      }
    }
  }

  /** Performs the get operation. */
  public double get() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource < 0) {
        return 0.0;
      }
      long[] chan1 = new long[1];
      long[] chan2 = new long[1];
      int[] error = new int[1];
      if (!m_vmx.getIO().InputCapture_GetChannelCounts(m_resource, chan1, chan2, error)) {
        VMXPiRuntime.logError("DutyCycleEncoder get", error[0]);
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
      } else if (m_assumedFrequency > 0.0) {
        long[] frequencyUs = new long[1];
        long[] dutyCycleUs = new long[1];
        if (m_vmx.getIO().PWMCapture_GetCount(m_resource, frequencyUs, dutyCycleUs, error)) {
          double duty = dutyCycleUs[0] & 0xFFFFFFFFL;
          double period = 1.0e6 / m_assumedFrequency;
          if (period > 0.0) {
            position = Math.max(0.0, Math.min(duty / period, 1.0));
          }
        }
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
        if (result >= m_fullRange) {
          result = 0.0;
        }
      }
      return result;
    }
  }

  /** Returns the frequency. */
  public int getFrequency() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource < 0) {
        return 0;
      }
      long[] frequencyUs = new long[1];
      long[] dutyCycleUs = new long[1];
      int[] error = new int[1];
      if (!m_vmx.getIO().PWMCapture_GetCount(m_resource, frequencyUs, dutyCycleUs, error)) {
        VMXPiRuntime.logError("DutyCycleEncoder getFrequency", error[0]);
        return 0;
      }
      long period = frequencyUs[0] & 0xFFFFFFFFL;
      if (period == 0) {
        return 0;
      }
      return (int) Math.round(1000000.0 / period);
    }
  }

  /** Returns whether connected. */
  public boolean isConnected() {
    return getFrequency() > m_frequencyThreshold;
  }

  /** Sets the connected frequency threshold. */
  public void setConnectedFrequencyThreshold(int frequency) {
    m_frequencyThreshold = Math.max(0, frequency);
  }

  /** Sets the duty cycle range. */
  public void setDutyCycleRange(double min, double max) {
    double low = Math.max(0.0, Math.min(min, 1.0));
    double high = Math.max(0.0, Math.min(max, 1.0));
    m_sensorMin = Math.min(low, high);
    m_sensorMax = Math.max(low, high);
  }

  /** Sets the assumed frequency. */
  public void setAssumedFrequency(double frequencyHz) {
    m_assumedFrequency = Math.max(0.0, frequencyHz);
  }

  /** Sets the inverted. */
  public void setInverted(boolean inverted) {
    m_inverted = inverted;
  }

  /** Returns the source channel. */
  public int getSourceChannel() {
    return m_channel;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("DutyCycleEncoder deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
