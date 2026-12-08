package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;

import java.util.function.DoubleUnaryOperator;

@Config
public class Shooter{
  //To be tuned
  public static double PIVOT_FORWARD = 0; //in, pivot offset from robot center
  public static double PIVOT_LEFT = 0; //in
  public static double EXIT_LENGTH = 4; //in, pivot to exit along barrel
  public static double EXIT_HEIGHT = 12; //in
  public static double LAUNCH_ANGLE = Math.toRadians(50);
  public static double SPEED_PER_RPM = 0.06; //in/s of exit speed per rpm
  public static double MAX_RPM = 6000;

  //Solver settings
  public static double G = 386.1; //in/s^2
  public static double T_MIN = 0.05; //s
  public static double T_MAX = 3; //s
  public static double T_TOL = 0.001; //s
  public static double YAW_TOL = 0.001; //rad
  public static int MAX_PASSES = 5;

  //Written by solve, for logs
  public static String reason = null;
  public static int passes = 0;
  public static double flightTime = Double.NaN;

  /**
   * Field frame, inches, radians, seconds. Returns {rpm, turret yaw relative to chassis},
   * or null with {@link #reason} set.
   */
  public static double[] solve(double x, double y, double heading,
                               double vx, double vy, double omega,
                               double aimX, double aimY, double aimZ){
    reason = null;
    passes = 0;
    flightTime = Double.NaN;

    double pivotX = x + PIVOT_FORWARD * Math.cos(heading) - PIVOT_LEFT * Math.sin(heading);
    double pivotY = y + PIVOT_FORWARD * Math.sin(heading) + PIVOT_LEFT * Math.cos(heading);
    double yaw = wrap(Math.atan2(aimY - pivotY, aimX - pivotX) - heading);
    double dz = aimZ - EXIT_HEIGHT;
    double tanLaunch = Math.tan(LAUNCH_ANGLE);
    double lastYawChange = Double.NaN;

    while(passes < MAX_PASSES){
      passes++;
      double exitX = pivotX + EXIT_LENGTH * Math.cos(heading + yaw);
      double exitY = pivotY + EXIT_LENGTH * Math.sin(heading + yaw);
      double exitVx = vx - omega * (exitY - y);
      double exitVy = vy + omega * (exitX - x);
      double dx = aimX - exitX;
      double dy = aimY - exitY;

      DoubleUnaryOperator wx = t -> dx / t - exitVx;
      DoubleUnaryOperator wy = t -> dy / t - exitVy;
      DoubleUnaryOperator wz = t -> (dz + 0.5 * G * t * t) / t;
      DoubleUnaryOperator f = t -> wz.applyAsDouble(t) - tanLaunch * Math.hypot(wx.applyAsDouble(t), wy.applyAsDouble(t));

      double fMin = f.applyAsDouble(T_MIN);
      double fMax = f.applyAsDouble(T_MAX);
      if(fMin >= 0 || fMax <= 0){
        reason = String.format("no flight time in [%.2f, %.2f] s: f(min)=%.1f, f(max)=%.1f", T_MIN, T_MAX, fMin, fMax);
        return null;
      }

      double t = BinarySearch.binarySearch(T_MIN, T_MAX, time -> f.applyAsDouble(time) > 0, T_TOL);
      double shotX = wx.applyAsDouble(t);
      double shotY = wy.applyAsDouble(t);
      double shotZ = wz.applyAsDouble(t);
      double newYaw = wrap(Math.atan2(shotY, shotX) - heading);
      double rpm = Math.sqrt(shotX * shotX + shotY * shotY + shotZ * shotZ) / SPEED_PER_RPM;

      if(rpm > MAX_RPM){
        reason = String.format("rpm %.0f > MAX_RPM %.0f", rpm, MAX_RPM);
        return null;
      }

      lastYawChange = wrap(newYaw - yaw);
      yaw = newYaw;
      if(Math.abs(lastYawChange) < YAW_TOL){
        flightTime = t;
        return new double[]{rpm, yaw};
      }
    }

    reason = String.format("yaw not converged after %d passes (last change %.4f rad)", passes, lastYawChange);
    return null;
  }

  private static double wrap(double angle){
    return Math.atan2(Math.sin(angle), Math.cos(angle));
  }
}
