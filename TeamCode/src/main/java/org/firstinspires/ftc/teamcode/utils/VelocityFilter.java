package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Kalman filter on [velocity, acceleration] for each field axis, fed by the localizer velocity.
 * Only the filtered velocity is used; the acceleration state lets it smooth without lag.
 */
@Config
public class VelocityFilter {
  private static final String TAG = "VelocityFilter";
  public static double JERK_Q = 3e4;
  public static double VELOCITY_NOISE = 1.3;
  public static double INITIAL_ACCEL_VARIANCE = 1e4;
  public static double MAX_GAP_SECONDS = 0.2;

  private final Axis x = new Axis();
  private final Axis y = new Axis();
  private long sampleNanos;
  private boolean started;
  private int resets;

  public VelocityFilter() {
    RobotLog.ii(TAG, "q=%.0f r=%.2f^2 initialAccelVar=%.0f maxGap=%.2fs",
        JERK_Q, VELOCITY_NOISE, INITIAL_ACCEL_VARIANCE, MAX_GAP_SECONDS);
  }

  public void update(Velocity fieldVelocity, long nanos) {
    double dt = (nanos - sampleNanos) / 1e9;
    if (started && dt <= 0) return;
    sampleNanos = nanos;
    if (!started || dt > MAX_GAP_SECONDS) {
      if (started) RobotLog.ii(TAG, "reset after %.3f s gap (reset #%d)", dt, resets + 1);
      resets++;
      started = true;
      x.reset(fieldVelocity.vx);
      y.reset(fieldVelocity.vy);
      return;
    }
    double r = VELOCITY_NOISE * VELOCITY_NOISE;
    x.step(fieldVelocity.vx, dt, JERK_Q, r);
    y.step(fieldVelocity.vy, dt, JERK_Q, r);
  }

  public double vx() {
    return x.v;
  }

  public double vy() {
    return y.v;
  }

  public double sampleSeconds() {
    return sampleNanos / 1e9;
  }

  private static class Axis {
    double v, a, p00, p01, p11;

    void reset(double measured) {
      v = measured;
      a = 0;
      p00 = VELOCITY_NOISE * VELOCITY_NOISE;
      p01 = 0;
      p11 = INITIAL_ACCEL_VARIANCE;
    }

    void step(double measured, double dt, double q, double r) {
      double predP00 = p00 + 2 * dt * p01 + dt * dt * p11 + q * dt * dt * dt / 3;
      double predP01 = p01 + dt * p11 + q * dt * dt / 2;
      double predP11 = p11 + q * dt;
      double predV = v + a * dt;
      double k0 = predP00 / (predP00 + r);
      double k1 = predP01 / (predP00 + r);
      double innovation = measured - predV;
      v = predV + k0 * innovation;
      a += k1 * innovation;
      p00 = (1 - k0) * predP00;
      p01 = (1 - k0) * predP01;
      p11 = predP11 - k1 * predP01;
    }
  }
}
