package org.firstinspires.ftc.teamcode.utils;

import java.util.Locale;

//The measured values of one physical shooter
public class ShooterConfig{
  public double pivotForward = 0; //in, pivot offset from the localizer tracking point
  public double pivotLeft = 0; //in
  public double exitLength = 4; //in, horizontal projection from pivot to ball center at release
  public double exitHeight = 12; //in
  public double launchAngle = Math.toRadians(50);
  public double speedPerRpm = 0.06; //in/s of exit speed per rpm
  public double maxRpm = 6000;
  public double drag = 0; //1/in, from the video fit
  public double lift = 0; //1/in, backspin lift from the video fit
  public double flywheelLead = 0.03; //s, flywheel delay (Td from the autotuner)
  public double turretLead = 0.03; //s, turret delay (Td from the autotuner)

  @Override
  public String toString(){
    return String.format(Locale.US,
        "pivot=(%.2f, %.2f) exit=(%.2f, %.2f) angle=%.1fdeg speedPerRpm=%.4f maxRpm=%.0f drag=%.5f lift=%.5f leads=(%.3f, %.3f)",
        pivotForward, pivotLeft, exitLength, exitHeight, Math.toDegrees(launchAngle), speedPerRpm, maxRpm,
        drag, lift, flywheelLead, turretLead);
  }
}
