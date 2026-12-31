// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.dio;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.DIOConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;

/** VMXPiDigitalInput driver for VMXPi digital input channels. */
public class VMXPiDigitalInput implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;

  public VMXPiDigitalInput(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (!m_vmx.IsOpen()) {
      return;
    }
    VMXIO io = m_vmx.getIO();
    DIOConfig config = new DIOConfig();
    config.SetInputMode(DIOConfig.InputMode.PULLUP);
    short[] handle = new short[1];
    int[] error = new int[1];
    if (io.ActivateSinglechannelResource(
        new VMXChannelInfo((short) m_channel, VMXChannelCapability.DigitalInput),
        config, handle, error)) {
      m_resource = Short.toUnsignedInt(handle[0]);
    }
  }

  public boolean get() {
    boolean[] value = new boolean[1];
    if (m_resource >= 0) {
      m_vmx.getIO().DIO_Get(m_resource, value, new int[1]);
    }
    return value[0];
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
