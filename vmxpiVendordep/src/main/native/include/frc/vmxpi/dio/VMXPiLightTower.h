// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/vmxpi/dio/VMXPiDigitalOutput.h>

namespace frc {

/// VMXPiLightTower driver for a 5-pin LED tower on VMXPi DIO channels.
class VMXPiLightTower {
 public:
  VMXPiLightTower(int continuousChannel, int redChannel, int greenChannel,
                  int yellowChannel, int buzzerChannel);

  void SetContinuous(bool value);
  void SetRed(bool value);
  void SetGreen(bool value);
  void SetYellow(bool value);
  void SetBuzzer(bool value);
  void AllOff();

 private:
  VMXPiDigitalOutput m_continuous;
  VMXPiDigitalOutput m_red;
  VMXPiDigitalOutput m_green;
  VMXPiDigitalOutput m_yellow;
  VMXPiDigitalOutput m_buzzer;
};

}  // namespace frc
