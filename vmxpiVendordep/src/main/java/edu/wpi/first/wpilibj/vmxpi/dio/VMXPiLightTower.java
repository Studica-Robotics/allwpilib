// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.dio;

/** VMXPiLightTower driver for a 5-pin LED tower on VMXPi DIO channels. */
public class VMXPiLightTower implements AutoCloseable {
  private final VMXPiDigitalOutput m_continuous;
  private final VMXPiDigitalOutput m_red;
  private final VMXPiDigitalOutput m_green;
  private final VMXPiDigitalOutput m_yellow;
  private final VMXPiDigitalOutput m_buzzer;

  public VMXPiLightTower(
      int continuousChannel,
      int redChannel,
      int greenChannel,
      int yellowChannel,
      int buzzerChannel) {
    m_continuous = new VMXPiDigitalOutput(continuousChannel);
    m_red = new VMXPiDigitalOutput(redChannel);
    m_green = new VMXPiDigitalOutput(greenChannel);
    m_yellow = new VMXPiDigitalOutput(yellowChannel);
    m_buzzer = new VMXPiDigitalOutput(buzzerChannel);
    allOff();
  }

  public void setContinuous(boolean value) {
    m_continuous.set(value);
  }

  public void setRed(boolean value) {
    m_red.set(value);
  }

  public void setGreen(boolean value) {
    m_green.set(value);
  }

  public void setYellow(boolean value) {
    m_yellow.set(value);
  }

  public void setBuzzer(boolean value) {
    m_buzzer.set(value);
  }

  public void allOff() {
    m_continuous.set(false);
    m_red.set(false);
    m_green.set(false);
    m_yellow.set(false);
    m_buzzer.set(false);
  }

  @Override
  public void close() {
    m_continuous.close();
    m_red.close();
    m_green.close();
    m_yellow.close();
    m_buzzer.close();
  }
}
