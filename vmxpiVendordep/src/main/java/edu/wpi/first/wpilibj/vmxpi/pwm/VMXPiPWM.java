// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.pwm;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.PWMGeneratorConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiPWM driver for VMXPi PWM generator outputs. */
public class VMXPiPWM implements AutoCloseable {
  private static final int kMaxDutyCycle = 5000;

  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private int m_portIndex = 0;
  private double m_speed = 0.0;
  private double m_position = 0.0;
  private int m_pulseTimeMicroseconds = 0;

  public VMXPiPWM(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    VMXChannelCapability capability = VMXChannelCapability.PWMGeneratorOutput;
    if (!io.ChannelSupportsCapability((short) m_channel, capability)
        && io.ChannelSupportsCapability(
            (short) m_channel, VMXChannelCapability.PWMGeneratorOutput2)) {
      capability = VMXChannelCapability.PWMGeneratorOutput2;
      m_portIndex = 1;
    }
    PWMGeneratorConfig config = new PWMGeneratorConfig(200);
    config.SetMaxDutyCycleValue(kMaxDutyCycle);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateSinglechannelResource(
        new VMXChannelInfo((short) m_channel, capability), config, handle, error)) {
      m_resource = Short.toUnsignedInt(handle[0]);
    }
  }

  private void setDutyCycle(int dutyCycle) {
    if (m_resource < 0) {
      return;
    }
    int clamped = Math.max(0, Math.min(dutyCycle, kMaxDutyCycle));
    m_vmx.getIO().PWMGenerator_SetDutyCycle(
        m_resource, (short) m_portIndex, clamped, new int[1]);
  }

  public void setSpeed(double speed) {
    speed = Math.max(-1.0, Math.min(speed, 1.0));
    int dutyCycle = (int) Math.round(1500.0 + speed * 500.0);
    m_speed = speed;
    m_pulseTimeMicroseconds = dutyCycle;
    setDutyCycle(dutyCycle);
  }

  public double getSpeed() {
    return m_speed;
  }

  public void setPosition(double position) {
    position = Math.max(0.0, Math.min(position, 1.0));
    int dutyCycle = (int) Math.round(1000.0 + position * 1000.0);
    m_position = position;
    m_pulseTimeMicroseconds = dutyCycle;
    setDutyCycle(dutyCycle);
  }

  public double getPosition() {
    return m_position;
  }

  public void setPulseTimeMicroseconds(int microseconds) {
    microseconds = Math.max(0, Math.min(microseconds, kMaxDutyCycle));
    m_pulseTimeMicroseconds = microseconds;
    setDutyCycle(microseconds);
  }

  public int getPulseTimeMicroseconds() {
    return m_pulseTimeMicroseconds;
  }

  public void setDisabled() {
    m_speed = 0.0;
    m_pulseTimeMicroseconds = 0;
    setDutyCycle(0);
  }

  public void setZeroLatch() {}

  public void setAlwaysHighMode() {
    m_pulseTimeMicroseconds = kMaxDutyCycle;
    setDutyCycle(kMaxDutyCycle);
  }

  public int getChannel() {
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
