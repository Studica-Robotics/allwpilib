// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.sensor;

import com.studica.vmx.InputCaptureConfig;
import com.studica.vmx.InputCaptureConfigBase;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;
import edu.wpi.first.wpilibj.vmxpi.dio.VMXPiDigitalOutput;

/** VMXPiUltrasonic driver for ping/echo ultrasonic sensors on VMXPi. */
public class VMXPiUltrasonic implements AutoCloseable {
  private static final double kMicrosecondsPerMillimeter = 5.8;
  private static final double kMicrosecondsPerInch = 148.0;
  private static final int kEchoTimeoutMs = 25;

  private final int m_echoChannel;
  private final VMXPi m_vmx;
  private final VMXPiDigitalOutput m_pingOutput;
  private int m_echoResource = -1;
  private volatile long m_lastPulseMicroseconds;

  /** Creates a new {@link VMXPiUltrasonic} instance. */
  public VMXPiUltrasonic(int pingChannel, int echoChannel) {
    m_echoChannel = echoChannel;
    m_pingOutput = new VMXPiDigitalOutput(pingChannel);
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      VMXIO io = m_vmx.getIO();
      InputCaptureConfig config = new InputCaptureConfig();
      config.SetSlaveMode(InputCaptureConfig.SlaveMode.SLAVEMODE_RESET);
      config.SetSlaveModeTriggerSource(InputCaptureConfig.SlaveModeTriggerSource.TRIGGER_DYNAMIC);
      config.SetCaptureChannelSource(
          InputCaptureConfigBase.CaptureChannel.CH1,
          InputCaptureConfig.CaptureChannelSource.CAPTURE_SIGNAL_DYNAMIC);
      config.SetCaptureChannelSource(
          InputCaptureConfigBase.CaptureChannel.CH2,
          InputCaptureConfig.CaptureChannelSource.CAPTURE_SIGNAL_DYNAMIC);
      boolean secondInput =
          io.ChannelSupportsCapability(
              (short) m_echoChannel, VMXChannelCapability.InputCaptureInput2);
      if (secondInput) {
        config.SetCaptureChannelActiveEdge(
            InputCaptureConfigBase.CaptureChannel.CH1,
            InputCaptureConfig.CaptureChannelActiveEdge.ACTIVE_FALLING);
        config.SetCaptureChannelActiveEdge(
            InputCaptureConfigBase.CaptureChannel.CH2,
            InputCaptureConfig.CaptureChannelActiveEdge.ACTIVE_RISING);
      } else {
        config.SetCaptureChannelActiveEdge(
            InputCaptureConfigBase.CaptureChannel.CH1,
            InputCaptureConfig.CaptureChannelActiveEdge.ACTIVE_RISING);
        config.SetCaptureChannelActiveEdge(
            InputCaptureConfigBase.CaptureChannel.CH2,
            InputCaptureConfig.CaptureChannelActiveEdge.ACTIVE_FALLING);
      }
      config.SetCaptureChannelPrescaler(
          InputCaptureConfigBase.CaptureChannel.CH1, InputCaptureConfig.CaptureChannelPrescaler.x1);
      config.SetCaptureChannelPrescaler(
          InputCaptureConfigBase.CaptureChannel.CH2, InputCaptureConfig.CaptureChannelPrescaler.x1);
      short filterNumber = config.GetClosestCaptureCaptureFilterNumSamples(2L);
      config.SetCaptureChannelFilter(InputCaptureConfigBase.CaptureChannel.CH1, filterNumber);
      config.SetCaptureChannelFilter(InputCaptureConfigBase.CaptureChannel.CH2, filterNumber);
      config.SetStallAction(InputCaptureConfig.StallAction.ACTION_NONE);
      VMXChannelCapability echoCapability =
          secondInput
              ? VMXChannelCapability.InputCaptureInput2
              : VMXChannelCapability.InputCaptureInput;
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_echoChannel, echoCapability), config, handle, error)) {
        m_echoResource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("Ultrasonic echo activation", error[0]);
      }
    }
  }

  /** Performs the ping operation. */
  public void ping() {
    long deadline;
    synchronized (VMXPiRuntime.getLock()) {
      m_lastPulseMicroseconds = 0;
      if (m_vmx == null || !m_vmx.IsOpen() || m_echoResource < 0) {
        return;
      }
      int[] error = new int[1];
      m_vmx.getIO().InputCapture_Reset(m_echoResource, error);
      m_pingOutput.pulseMicroseconds(10);
      deadline = System.nanoTime() + kEchoTimeoutMs * 1_000_000L;
    }
    long[] chan1 = new long[1];
    long[] chan2 = new long[1];
    while (true) {
      synchronized (VMXPiRuntime.getLock()) {
        if (!m_vmx.IsOpen() || m_echoResource < 0) {
          return;
        }
        int[] error = new int[1];
        if (m_vmx.getIO().InputCapture_GetChannelCounts(m_echoResource, chan1, chan2, error)) {
          long pulse = chan2[0];
          if (pulse > 0) {
            m_lastPulseMicroseconds = pulse;
            return;
          }
        } else {
          VMXPiRuntime.logError("Ultrasonic ping", error[0]);
          return;
        }
      }
      if (System.nanoTime() >= deadline) {
        return;
      }
      try {
        Thread.sleep(1);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        return;
      }
    }
  }

  /** Returns the range mm. */
  public double getRangeMM() {
    return isRangeValid() ? m_lastPulseMicroseconds / kMicrosecondsPerMillimeter : 0.0;
  }

  /** Returns the range inches. */
  public double getRangeInches() {
    return isRangeValid() ? m_lastPulseMicroseconds / kMicrosecondsPerInch : 0.0;
  }

  /** Returns the last range in meters, or 0 if no valid echo was received. */
  public double getRange() {
    return getRangeMM() / 1000.0;
  }

  /** Returns whether range valid. */
  public boolean isRangeValid() {
    return m_lastPulseMicroseconds > 0;
  }

  /** Returns the echo channel. */
  public int getEchoChannel() {
    return m_echoChannel;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    m_pingOutput.close();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_echoResource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_echoResource, error)) {
          VMXPiRuntime.logError("Ultrasonic deallocate", error[0]);
        }
        m_echoResource = -1;
      }
    }
  }
}
