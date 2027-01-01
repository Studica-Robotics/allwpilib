// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.pwm;

import com.studica.vmx.PWMGeneratorConfig;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiPWM driver for VMXPi PWM generator outputs. */
public class VMXPiPWM implements AutoCloseable {
  private static final int kMaxDutyCycle = 5000;
  private static final int kPwmFrequencyHz = 200;

  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;
  private int m_portIndex;
  private volatile double m_speed;
  private volatile double m_position;
  private volatile int m_pulseTimeMicroseconds;

  /** Creates a new {@link VMXPiPWM} instance. */
  public VMXPiPWM(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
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
      PWMGeneratorConfig config = new PWMGeneratorConfig(kPwmFrequencyHz);
      config.SetMaxDutyCycleValue(kMaxDutyCycle);
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_channel, capability), config, handle, error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("PWM activation", error[0]);
      }
    }
  }

  private void setDutyCycle(int dutyCycle) {
    if (m_resource < 0) {
      return;
    }
    synchronized (VMXPiRuntime.getLock()) {
      int clamped = Math.max(0, Math.min(dutyCycle, kMaxDutyCycle));
      int[] error = new int[1];
      if (!m_vmx
          .getIO()
          .PWMGenerator_SetDutyCycle(m_resource, (short) m_portIndex, clamped, error)) {
        VMXPiRuntime.logError("PWM SetDutyCycle", error[0]);
      }
    }
  }

  /** Sets the speed. */
  public void setSpeed(double speed) {
    speed = Math.max(-1.0, Math.min(speed, 1.0));
    int dutyCycle = (int) Math.round(1500.0 + speed * 500.0);
    m_speed = speed;
    m_pulseTimeMicroseconds = dutyCycle;
    setDutyCycle(dutyCycle);
  }

  /** Returns the speed. */
  public double getSpeed() {
    return m_speed;
  }

  /** Sets the position. */
  public void setPosition(double position) {
    position = Math.max(0.0, Math.min(position, 1.0));
    int dutyCycle = (int) Math.round(1000.0 + position * 1000.0);
    m_position = position;
    m_pulseTimeMicroseconds = dutyCycle;
    setDutyCycle(dutyCycle);
  }

  /** Returns the position. */
  public double getPosition() {
    return m_position;
  }

  /** Sets the pulse time microseconds. */
  public void setPulseTimeMicroseconds(int microseconds) {
    microseconds = Math.max(0, Math.min(microseconds, kMaxDutyCycle));
    m_pulseTimeMicroseconds = microseconds;
    setDutyCycle(microseconds);
  }

  /** Returns the pulse time microseconds. */
  public int getPulseTimeMicroseconds() {
    return m_pulseTimeMicroseconds;
  }

  /** Sets the disabled. */
  public void setDisabled() {
    m_speed = 0.0;
    m_pulseTimeMicroseconds = 0;
    setDutyCycle(0);
  }

  /** Sets the zero latch. */
  public void setZeroLatch() {
    m_position = 0.0;
    setDisabled();
  }

  /** Sets the always high mode. */
  public void setAlwaysHighMode() {
    m_pulseTimeMicroseconds = kMaxDutyCycle;
    setDutyCycle(kMaxDutyCycle);
  }

  /** Returns the channel. */
  public int getChannel() {
    return m_channel;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("PWM deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
