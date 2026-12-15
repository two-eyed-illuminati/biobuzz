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
  public static double DRAG = 0; //1/in, from the video fit
  public static double LIFT = 0; //1/in, backspin lift from the video fit

  //Solver settings
  public static double G = 386.1; //in/s^2
  public static double T_MIN = 0.05; //s
  public static double T_MAX = 3; //s
  public static double T_TOL = 0.001; //s
  public static double YAW_TOL = 0.001; //rad
  public static int MAX_PASSES = 5;
  public static double AIM_TOL = 0.5; //in, allowed miss of the simulated shot
  public static int MAX_AIM_PASSES = 8;
  public static double SIM_DT = 0.005; //s

  //Written by solve, for logs
  public static String reason = null;
  public static int passes = 0;
  public static int aimPasses = 0;
  public static double flightTime = Double.NaN;

  /**
   * Field frame, inches, radians, seconds. Returns {rpm, turret yaw relative to chassis},
   * or null with {@link #reason} set.
   */
  public static double[] solve(double x, double y, double heading,
                               double vx, double vy, double omega,
                               double aimX, double aimY, double aimZ){
    passes = 0;
    double virtualX = aimX;
    double virtualY = aimY;
    double virtualZ = aimZ;
    double miss = Double.NaN;

    //Aim the drag-free solution past the target by however far the dragged ball misses it
    for(aimPasses = 1; aimPasses <= MAX_AIM_PASSES; aimPasses++){
      double[] shot = solveVacuum(x, y, heading, vx, vy, omega, virtualX, virtualY, virtualZ);
      if(shot == null) return null;

      double[] ball = simulate(x, y, heading, vx, vy, omega, shot, aimX, aimY);
      if(ball == null){
        flightTime = Double.NaN;
        reason = String.format("ball with drag does not reach the target distance at rpm %.0f", shot[0]);
        return null;
      }

      double missX = aimX - ball[0];
      double missY = aimY - ball[1];
      double missZ = aimZ - ball[2];
      miss = Math.sqrt(missX * missX + missY * missY + missZ * missZ);
      if(miss < AIM_TOL){
        flightTime = ball[3];
        return shot;
      }
      virtualX += missX;
      virtualY += missY;
      virtualZ += missZ;
    }

    flightTime = Double.NaN;
    reason = String.format("drag aim not converged after %d passes (miss %.1f in)", MAX_AIM_PASSES, miss);
    return null;
  }

  //Returns {x, y, z, t} of the ball when it has travelled as far as the aim point, or null if it never does
  private static double[] simulate(double x, double y, double heading,
                                   double vx, double vy, double omega,
                                   double[] shot, double aimX, double aimY){
    double turret = heading + shot[1];
    double forwardX = Math.cos(turret);
    double forwardY = Math.sin(turret);
    double exitX = x + PIVOT_FORWARD * Math.cos(heading) - PIVOT_LEFT * Math.sin(heading) + EXIT_LENGTH * forwardX;
    double exitY = y + PIVOT_FORWARD * Math.sin(heading) + PIVOT_LEFT * Math.cos(heading) + EXIT_LENGTH * forwardY;
    double speed = shot[0] * SPEED_PER_RPM;
    double horizontal = speed * Math.cos(LAUNCH_ANGLE);

    double[] state = {exitX, exitY, EXIT_HEIGHT,
        vx - omega * (exitY - y) + horizontal * forwardX,
        vy + omega * (exitX - x) + horizontal * forwardY,
        speed * Math.sin(LAUNCH_ANGLE)};
    double range = Math.hypot(aimX - exitX, aimY - exitY);
    double towardX = (aimX - exitX) / range;
    double towardY = (aimY - exitY) / range;
    double travelled = 0;

    for(double t = 0; t < T_MAX; t += SIM_DT){
      double[] mid = step(state, state, SIM_DT / 2, forwardX, forwardY);
      double[] next = step(state, mid, SIM_DT, forwardX, forwardY);
      double nextTravelled = (next[0] - exitX) * towardX + (next[1] - exitY) * towardY;
      if(nextTravelled >= range){
        double fraction = (range - travelled) / (nextTravelled - travelled);
        return new double[]{
            state[0] + fraction * (next[0] - state[0]),
            state[1] + fraction * (next[1] - state[1]),
            state[2] + fraction * (next[2] - state[2]),
            t + fraction * SIM_DT};
      }
      state = next;
      travelled = nextTravelled;
    }
    return null;
  }

  //Advances state {x, y, z, vx, vy, vz} by dt with the derivative at slope
  private static double[] step(double[] state, double[] slope, double dt, double forwardX, double forwardY){
    double vx = slope[3];
    double vy = slope[4];
    double vz = slope[5];
    double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
    double ax = -speed * (DRAG * vx + LIFT * vz * forwardX);
    double ay = -speed * (DRAG * vy + LIFT * vz * forwardY);
    double az = -G - speed * (DRAG * vz - LIFT * (vx * forwardX + vy * forwardY));
    return new double[]{
        state[0] + dt * vx, state[1] + dt * vy, state[2] + dt * vz,
        state[3] + dt * ax, state[4] + dt * ay, state[5] + dt * az};
  }

  private static double[] solveVacuum(double x, double y, double heading,
                                      double vx, double vy, double omega,
                                      double aimX, double aimY, double aimZ){
    reason = null;
    flightTime = Double.NaN;

    double pivotX = x + PIVOT_FORWARD * Math.cos(heading) - PIVOT_LEFT * Math.sin(heading);
    double pivotY = y + PIVOT_FORWARD * Math.sin(heading) + PIVOT_LEFT * Math.cos(heading);
    double yaw = wrap(Math.atan2(aimY - pivotY, aimX - pivotX) - heading);
    double dz = aimZ - EXIT_HEIGHT;
    double tanLaunch = Math.tan(LAUNCH_ANGLE);
    double lastYawChange = Double.NaN;

    for(int pass = 0; pass < MAX_PASSES; pass++){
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
        return new double[]{rpm, yaw};
      }
    }

    reason = String.format("yaw not converged after %d passes (last change %.4f rad)", MAX_PASSES, lastYawChange);
    return null;
  }

  private static double wrap(double angle){
    return Math.atan2(Math.sin(angle), Math.cos(angle));
  }
}
