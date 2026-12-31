// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <gtest/gtest.h>

#include <frc/vmxpi/can/VMXPiColore.h>
#include <frc/vmxpi/can/VMXPiNavx3.h>
#include <frc/vmxpi/can/VMXPiParsec.h>
#include <frc/vmxpi/can/VMXPiTitan.h>

TEST(VMXPiProtocolTest, ColoreAddress) {
  EXPECT_EQ(frc::VMXPiColore::GetAddressForCanID(5, 1),
            COLORE_BASE + COLORE_OFFSET + 5);
}

TEST(VMXPiProtocolTest, ParsecAddress) {
  EXPECT_EQ(frc::VMXPiParsec::GetAddressForCanID(3, PARSEC_GETCONFIG),
            PARSEC_BASE + PARSEC_OFFSET * PARSEC_GETCONFIG + 3);
}

TEST(VMXPiProtocolTest, Navx3AddressLayout) {
  EXPECT_EQ(NAVX3_BASE + NAVX3_OFFSET * NAVX3_API_YAW + 7,
            0x040C0000u + 0x40u * 5u + 7u);
}

TEST(VMXPiProtocolTest, TitanAddressLayout) {
  EXPECT_EQ(VMXPI_TITAN_BASE + VMXPI_TITAN_OFFSET * 37 + 12,
            0x020C0000u + 64u * 37u + 12u);
}
