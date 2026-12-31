// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.sensor;

import edu.wpi.first.wpilibj.vmxpi.dio.VMXPiDigitalOutput;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.InputCaptureConfig;
import com.kauailabs.vmx.InputCaptureConfigBase;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiUltrasonic driver for ping/echo ultrasonic sensors on VMXPi. */
public class VMXPiUltrasonic implements AutoCloseable {
  private static final double kMicrosecondsPerMillimeter = 5.8;
  private static final double kMicrosecondsPerInch = 148.0;

  private final int m_echoChannel;
  private final VMXPi m_vmx;
  private final VMXPiDigitalOutput m_pingOutput;
  private int m_echoResource = -1;
  private long m_lastPulseMicroseconds;

  public VMXPiUltrasonic(int pingChannel, int echoChannel) {
    m_echoChannel = echoChannel;
    m_pingOutput = new VMXPiDigitalOutput(pingChannel);
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    InputCaptureConfig config = new InputCaptureConfig();
    config.SetSlaveMode(InputCaptureConfig.SlaveMode.SLAVEMODE_RESET);
    config.SetSlaveModeTriggerSource(
        InputCaptureConfig.SlaveModeTriggerSource.TRIGGER_DYNAMIC);
    config.SetCaptureChannelSource(
        InputCaptureConfigBase.CaptureChannel.CH1,
        InputCaptureConfig.CaptureChannelSource.CAPTURE_SIGNAL_DYNAMIC);
    config.SetCaptureChannelSource(
        InputCaptureConfigBase.CaptureChannel.CH2,
        InputCaptureConfig.CaptureChannelSource.CAPTURE_SIGNAL_DYNAMIC);
    boolean secondInput =
        io.ChannelSupportsCapability(
            (short) m_echoChannel, VMXChannelCapability.InputCaptureInput2);
    VMXChannelCapability echoCapability =
        secondInput
            ? VMXChannelCapability.InputCaptureInput2
            : VMXChannelCapability.InputCaptureInput;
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
        InputCaptureConfigBase.CaptureChannel.CH1,
        InputCaptureConfig.CaptureChannelPrescaler.x1);
    config.SetCaptureChannelPrescaler(
        InputCaptureConfigBase.CaptureChannel.CH2,
        InputCaptureConfig.CaptureChannelPrescaler.x1);
    short filterNumber = config.GetClosestCaptureCaptureFilterNumSamples(2L);
    config.SetCaptureChannelFilter(
        InputCaptureConfigBase.CaptureChannel.CH1, filterNumber);
    config.SetCaptureChannelFilter(
        InputCaptureConfigBase.CaptureChannel.CH2, filterNumber);
    config.SetStallAction(InputCaptureConfig.StallAction.ACTION_NONE);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateSinglechannelResource(
        new VMXChannelInfo((short) m_echoChannel, echoCapability),
        config, handle, error)) {
      m_echoResource = Short.toUnsignedInt(handle[0]);
    }
  }

  public void ping() {
    m_pingOutput.pulseMicroseconds(10);
    m_vmx.getTime().DelayMilliseconds(5);
    m_lastPulseMicroseconds = 0;
    if (m_echoResource < 0) {
      return;
    }
    long[] chan1 = new long[1];
    long[] chan2 = new long[1];
    if (m_vmx.getIO().InputCapture_GetChannelCounts(
        m_echoResource, chan1, chan2, new int[1])) {
      m_lastPulseMicroseconds = chan2[0] & 0xFFFFFFFFL;
    }
  }

  public double getRangeMM() {
    return isRangeValid()
        ? (double) m_lastPulseMicroseconds / kMicrosecondsPerMillimeter
        : 0.0;
  }

  public double getRangeInches() {
    return isRangeValid()
        ? (double) m_lastPulseMicroseconds / kMicrosecondsPerInch
        : 0.0;
  }

  public boolean isRangeValid() {
    return m_lastPulseMicroseconds > 0;
  }

  public int getEchoChannel() {
    return m_echoChannel;
  }

  @Override
  public void close() {
    m_pingOutput.close();
    if (m_echoResource >= 0) {
      m_vmx.getIO().DeallocateResource(m_echoResource, new int[1]);
      m_echoResource = -1;
    }
  }
}
