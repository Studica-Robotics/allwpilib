// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/dio/VMXPiLightTower.h>

namespace frc {

VMXPiLightTower::VMXPiLightTower(int continuousChannel, int redChannel,
                                 int greenChannel, int yellowChannel,
                                 int buzzerChannel)
    : m_continuous{continuousChannel},
      m_red{redChannel},
      m_green{greenChannel},
      m_yellow{yellowChannel},
      m_buzzer{buzzerChannel} {
  AllOff();
}

void VMXPiLightTower::SetContinuous(bool value) {
  m_continuous.Set(value);
}

void VMXPiLightTower::SetRed(bool value) {
  m_red.Set(value);
}

void VMXPiLightTower::SetGreen(bool value) {
  m_green.Set(value);
}

void VMXPiLightTower::SetYellow(bool value) {
  m_yellow.Set(value);
}

void VMXPiLightTower::SetBuzzer(bool value) {
  m_buzzer.Set(value);
}

void VMXPiLightTower::AllOff() {
  m_continuous.Set(false);
  m_red.Set(false);
  m_green.Set(false);
  m_yellow.Set(false);
  m_buzzer.Set(false);
}

}  // namespace frc
