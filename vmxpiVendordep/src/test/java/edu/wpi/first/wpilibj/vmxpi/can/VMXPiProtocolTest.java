// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.can;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class VMXPiProtocolTest {
  @Test
  void coloreAddress() {
    assertEquals(0x0D0C0000L + 0x40L + 5, VMXPiColore.getAddressForCanID(5, 1));
  }

  @Test
  void parsecAddress() {
    assertEquals(0x060C0000L + 0x40L * 16 + 3, VMXPiParsec.getAddressForCanID(3, 16));
  }

  @Test
  void navx3AddressLayout() {
    assertEquals(0x040C0000L + 0x40L * 5 + 7, VMXPiNavx3.getAddressForCanID(7, 5));
  }

  @Test
  void titanAddressLayout() {
    assertEquals(0x020C0000L + 64L * 37 + 12, VMXPiTitan.getAddressForCanID(12, 37));
  }

  @Test
  void titanKeepAliveWithinDeviceTimeout() {
    assertTrue(VMXPiTitan.kKeepAlivePeriodMs > 0);
    assertTrue(VMXPiTitan.kKeepAlivePeriodMs < 200);
  }
}
