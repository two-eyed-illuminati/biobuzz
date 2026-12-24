package org.firstinspires.ftc.teamcode.utils.helpers;

import java.util.OptionalDouble;

public final class Angles {
  private Angles() {}

  /**
   * Returns the equivalent target in [min, max] closest to current, in degrees.
   * Ties favor the higher angle. Invalid inputs or unreachable targets return empty.
   */
  public static OptionalDouble nearest(double target, double current, double min, double max) {
    if (!Double.isFinite(target) || !Double.isFinite(current)
        || !Double.isFinite(min) || !Double.isFinite(max) || min > max) {
      return OptionalDouble.empty();
    }

    double firstTurn = Math.ceil((min - target) / 360);
    double lastTurn = Math.floor((max - target) / 360);
    if (firstTurn > lastTurn) return OptionalDouble.empty();

    double nearestTurn = Math.round((current - target) / 360);
    double angle = target + 360 * Clamp.clamp(nearestTurn, firstTurn, lastTurn);
    return angle >= min && angle <= max ? OptionalDouble.of(angle) : OptionalDouble.empty();
  }
}
