package org.firstinspires.ftc.teamcode.utils;

import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public final class WeaverConfig {
  public static final double FIELD_SIZE = 141.5;
  private static final double HIVE_SUPPORT_SPACING = 49.46;
  private static final double HIVE_SUPPORT_LENGTH = 38.95;
  private static final double HIVE_SUPPORT_THICKNESS = 2;
  private static final double FLOWER_RADIUS = 3;
  private static final double FLOWER_CENTER_FROM_WALL = 1;

  public static final List<Zone> FIELD_OBSTACLES = new ArrayList<>(Arrays.asList(
    new PolygonZone(new Point(FIELD_SIZE / 2 - HIVE_SUPPORT_SPACING / 2, FIELD_SIZE / 2), HIVE_SUPPORT_THICKNESS, HIVE_SUPPORT_LENGTH),
    new PolygonZone(new Point(FIELD_SIZE / 2 + HIVE_SUPPORT_SPACING / 2, FIELD_SIZE / 2), HIVE_SUPPORT_THICKNESS, HIVE_SUPPORT_LENGTH),
    new CircleZone(new Point(48, FIELD_SIZE - FLOWER_CENTER_FROM_WALL), FLOWER_RADIUS),
    new CircleZone(new Point(FIELD_SIZE - FLOWER_CENTER_FROM_WALL, 96), FLOWER_RADIUS),
    new CircleZone(new Point(FLOWER_CENTER_FROM_WALL, 48), FLOWER_RADIUS),
    new CircleZone(new Point(96, FLOWER_CENTER_FROM_WALL), FLOWER_RADIUS)
  ));

  public static final PathConfig PATH_CONFIG = new PathConfig().intakeWidth(8.0).clearance(2.0);
  public final List<Zone> obstacles = FIELD_OBSTACLES;

  public WeaverConfig() {
    apply();
  }

  public static boolean outsideField(double x, double y, double heading) {
    double width = PATH_CONFIG.getRobotWidth();
    double height = PATH_CONFIG.getRobotHeight();
    double cos = Math.abs(Math.cos(heading));
    double sin = Math.abs(Math.sin(heading));
    double halfX = (width * cos + height * sin) / 2;
    double halfY = (width * sin + height * cos) / 2;
    return x < halfX || x > FIELD_SIZE - halfX
        || y < halfY || y > FIELD_SIZE - halfY;
  }

  public static boolean clearOfObstacles(double x, double y, double heading, List<Zone> obstacles, double clearance) {
    if (obstacles.isEmpty()) return true;
    PolygonZone robot = new PolygonZone(new Point(x, y), PATH_CONFIG.getRobotWidth(), PATH_CONFIG.getRobotHeight(), heading);
    for (Zone obstacle : obstacles) {
      double distance = robot.distanceTo(obstacle);
      if (clearance == 0 ? distance == 0 : distance < clearance) return false;
    }
    return true;
  }

  public static void apply() {
    Weaver.setConfig(PATH_CONFIG);
    System.out.println("WeaverConfig: " + PATH_CONFIG + ", field size=" + FIELD_SIZE
      + ", field obstacles=" + FIELD_OBSTACLES.size());
  }
}
