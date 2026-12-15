package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.function.DoubleUnaryOperator;

@Config
public class Shooter{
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
  public static double RATE_STEP = 0.03; //s

  //Written by solve, for logs
  public String reason = null;
  public int passes = 0;
  public int aimPasses = 0;
  public double flightTime = Double.NaN;
  public double flywheelLead = Double.NaN;
  public double turretLead = Double.NaN;

  private final ShooterConfig config;

  public Shooter(ShooterConfig config){
    this.config = config;
    RobotLog.ii("Shooter", "%s", config);
  }

  /**
   * Solves once per actuator, for where the robot will be when that actuator responds,
   * assuming constant velocity. sampleAge is the time since vx and vy were measured.
   * Returns {rpm, yaw, rpm per second, yaw rad per second}, or null with {@link #reason} set.
   */
  public double[] aim(double x, double y, double heading,
                      double vx, double vy, double omega, double sampleAge,
                      double aimX, double aimY, double aimZ){
    flywheelLead = sampleAge + config.flywheelLead;
    turretLead = sampleAge + config.turretLead;

    double[][] flywheel = solveAhead(flywheelLead, x, y, heading, vx, vy, omega, aimX, aimY, aimZ);
    if(flywheel == null) return null;
    double[][] turret = solveAhead(turretLead, x, y, heading, vx, vy, omega, aimX, aimY, aimZ);
    if(turret == null) return null;

    return new double[]{
        flywheel[0][0],
        turret[0][1],
        (flywheel[1][0] - flywheel[0][0]) / RATE_STEP,
        wrap(turret[1][1] - turret[0][1]) / RATE_STEP};
  }

  //Returns the solutions at lead and at lead + RATE_STEP, or null if either fails
  private double[][] solveAhead(double lead, double x, double y, double heading,
                                double vx, double vy, double omega,
                                double aimX, double aimY, double aimZ){
    double[][] solutions = new double[2][];
    for(int i = 0; i < solutions.length; i++){
      double ahead = lead + i * RATE_STEP;
      solutions[i] = solve(x + vx * ahead, y + vy * ahead, heading + omega * ahead,
          vx, vy, omega, aimX, aimY, aimZ);
      if(solutions[i] == null) return null;
    }
    return solutions;
  }

  /**
   * Field frame, inches, radians, seconds. Returns {rpm, turret yaw relative to chassis},
   * or null with {@link #reason} set.
   */
  public double[] solve(double x, double y, double heading,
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
  private double[] simulate(double x, double y, double heading,
                            double vx, double vy, double omega,
                            double[] shot, double aimX, double aimY){
    double turret = heading + shot[1];
    double forwardX = Math.cos(turret);
    double forwardY = Math.sin(turret);
    double exitX = x + config.pivotForward * Math.cos(heading) - config.pivotLeft * Math.sin(heading) + config.exitLength * forwardX;
    double exitY = y + config.pivotForward * Math.sin(heading) + config.pivotLeft * Math.cos(heading) + config.exitLength * forwardY;
    double speed = shot[0] * config.speedPerRpm;
    double horizontal = speed * Math.cos(config.launchAngle);

    double[] state = {exitX, exitY, config.exitHeight,
        vx - omega * (exitY - y) + horizontal * forwardX,
        vy + omega * (exitX - x) + horizontal * forwardY,
        speed * Math.sin(config.launchAngle)};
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
  private double[] step(double[] state, double[] slope, double dt, double forwardX, double forwardY){
    double vx = slope[3];
    double vy = slope[4];
    double vz = slope[5];
    double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
    double ax = -speed * (config.drag * vx + config.lift * vz * forwardX);
    double ay = -speed * (config.drag * vy + config.lift * vz * forwardY);
    double az = -G - speed * (config.drag * vz - config.lift * (vx * forwardX + vy * forwardY));
    return new double[]{
        state[0] + dt * vx, state[1] + dt * vy, state[2] + dt * vz,
        state[3] + dt * ax, state[4] + dt * ay, state[5] + dt * az};
  }

  private double[] solveVacuum(double x, double y, double heading,
                               double vx, double vy, double omega,
                               double aimX, double aimY, double aimZ){
    reason = null;
    flightTime = Double.NaN;

    double pivotX = x + config.pivotForward * Math.cos(heading) - config.pivotLeft * Math.sin(heading);
    double pivotY = y + config.pivotForward * Math.sin(heading) + config.pivotLeft * Math.cos(heading);
    double yaw = wrap(Math.atan2(aimY - pivotY, aimX - pivotX) - heading);
    double dz = aimZ - config.exitHeight;
    double tanLaunch = Math.tan(config.launchAngle);
    double lastYawChange = Double.NaN;

    for(int pass = 0; pass < MAX_PASSES; pass++){
      passes++;
      double exitX = pivotX + config.exitLength * Math.cos(heading + yaw);
      double exitY = pivotY + config.exitLength * Math.sin(heading + yaw);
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
      double rpm = Math.sqrt(shotX * shotX + shotY * shotY + shotZ * shotZ) / config.speedPerRpm;

      if(rpm > config.maxRpm){
        reason = String.format("rpm %.0f > maxRpm %.0f", rpm, config.maxRpm);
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
