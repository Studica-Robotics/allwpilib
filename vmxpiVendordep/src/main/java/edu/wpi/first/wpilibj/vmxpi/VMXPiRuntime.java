// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

import com.kauailabs.vmx.I2CConfig;
import com.kauailabs.vmx.VMXChannelCapability;
import com.kauailabs.vmx.VMXChannelInfo;
import com.kauailabs.vmx.VMXCAN;
import com.kauailabs.vmx.VMXIO;
import com.kauailabs.vmx.VMXPi;
import java.math.BigInteger;

/** Process-wide VMXPi SDK access. */
public final class VMXPiRuntime {
  private static VMXPi s_vmx;
  private static int s_i2cResource = -1;
  private static boolean s_i2cInitialized;
  private static long s_canStream;
  private static boolean s_canInitialized;

  private VMXPiRuntime() {}

  public static synchronized VMXPi getVMXPi() {
    if (s_vmx == null) {
      s_vmx = new VMXPi(true, (short) 50);
    }
    return s_vmx;
  }

  public static synchronized int getI2CResource() {
    if (s_i2cInitialized) {
      return s_i2cResource;
    }
    VMXPi vmx = getVMXPi();
    if (vmx.IsOpen()) {
      VMXIO io = vmx.getIO();
      short sda = io.GetSoleChannelIndex(VMXChannelCapability.I2C_SDA);
      short scl = io.GetSoleChannelIndex(VMXChannelCapability.I2C_SCL);
      VMXChannelInfo sdaInfo = new VMXChannelInfo(sda, VMXChannelCapability.I2C_SDA);
      VMXChannelInfo sclInfo = new VMXChannelInfo(scl, VMXChannelCapability.I2C_SCL);
      I2CConfig config = new I2CConfig();
      short[] handle = new short[1];
      int[] error = new int[1];
      if (io.ActivateDualchannelResource(sdaInfo, sclInfo, config, handle, error)) {
        s_i2cResource = Short.toUnsignedInt(handle[0]);
      }
    }
    s_i2cInitialized = true;
    return s_i2cResource;
  }

  public static synchronized long getCANReceiveStream() {
    if (s_canInitialized) {
      return s_canStream;
    }
    VMXPi vmx = getVMXPi();
    if (vmx.IsOpen()) {
      VMXCAN can = vmx.getCAN();
      long[] handle = new long[1];
      int[] error = new int[1];
      if (can.OpenReceiveStream(handle, 0L, 0L, 100L, error)) {
        can.EnableReceiveStreamBlackboard(handle[0], true, error);
        s_canStream = handle[0];
      }
    }
    s_canInitialized = true;
    return s_canStream;
  }

  public static long getTimestampBaseTime() {
    VMXPi vmx = getVMXPi();
    if (vmx == null || !vmx.IsOpen()) {
      return 0L;
    }
    BigInteger microseconds = vmx.getTime().GetCurrentTotalMicroseconds();
    return microseconds.divide(BigInteger.valueOf(1000L)).longValue();
  }
}
