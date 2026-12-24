package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import com.skeletonarmy.marrow.weaver.PathRoute;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.utils.TeleOpMode;
import org.firstinspires.ftc.teamcode.utils.Robot;
import org.firstinspires.ftc.teamcode.utils.WeaverConfig;
import org.firstinspires.ftc.teamcode.utils.helpers.ZoneGoal;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTeleOp extends TeleOpMode {
  private static final double HIVE_CENTER_SPACING = 96;
  private static final double SHOOT_X = 82;
  private static final double SHOOT_ZONE_WIDTH = 30;
  private static final double SHOOT_ZONE_HEIGHT = 24;
  private static final double STOP_DEPTH = 7;
  private static final Zone RIGHT_HIVE_SHOOT_ZONE = new PolygonZone(
    new Point(SHOOT_X, 70.75 + HIVE_CENTER_SPACING / 2), SHOOT_ZONE_WIDTH, SHOOT_ZONE_HEIGHT);
  private static final Zone LEFT_HIVE_SHOOT_ZONE = new PolygonZone(
    new Point(SHOOT_X, 70.75 - HIVE_CENTER_SPACING / 2), SHOOT_ZONE_WIDTH, SHOOT_ZONE_HEIGHT);
  private static final double STICK_DEADBAND = 0.1;

  private final WeaverConfig weaverConfig = new WeaverConfig();
  private boolean autoDriving = false;
  private boolean leftStickOverrideReady = false;
  private boolean rightStickOverrideReady = false;
  private boolean pollenShooterRunning = false;

  @Override
  protected void onLoop() {
    if (gamepad1.xWasPressed()) {
      telemetry.addLine("Autodrive Left Triggered");
      startAutoDrive(LEFT_HIVE_SHOOT_ZONE);
    }
    if (gamepad1.bWasPressed()) {
      telemetry.addLine("Autodrive Right Triggered");
      startAutoDrive(RIGHT_HIVE_SHOOT_ZONE);
    }
    if (gamepad1.right_trigger > 0.8){
      telemetry.addLine("Enable Full Transfer");
      Robot.fullTransfer.motor.setPower(1);
    }
    else{
      telemetry.addLine("Disable Full Transfer");
      Robot.fullTransfer.motor.setPower(0);
    }
    if (gamepad1.leftTriggerWasPressed()){
      telemetry.addLine("Toggle Shooting");
      pollenShooterRunning = !pollenShooterRunning;
    }
    Robot.pollenShooter.setPos(-16714.28571429);

    Robot.shotBlocker.setPos(pollenShooterRunning ? Robot.SHOT_BLOCKER_OPEN : Robot.SHOT_BLOCKER_BLOCKING);

    boolean leftStickMoved = Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND
      || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND;
    boolean rightStickMoved = Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
    if (autoDriving) {
      leftStickOverrideReady |= !leftStickMoved;
      rightStickOverrideReady |= !rightStickMoved;
      boolean driverOverride = (leftStickOverrideReady && leftStickMoved)
        || (rightStickOverrideReady && rightStickMoved);
      if (driverOverride || !Robot.follower.isBusy()) {
        autoDriving = false;
      }
    }
    Robot.telemetry.addData("Auto driving", autoDriving);
    Robot.telemetry.addData("Override ready (left, right)", leftStickOverrideReady + ", " + rightStickOverrideReady);

    if (!autoDriving) {
      double driverForward = Robot.toField(new Pose(0, 0, Robot.DRIVER_FORWARD_HEADING)).heading();
      double heading = Robot.follower.pose().heading();

      Robot.follower.manual(ManualDrive.fieldCentric(
        -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
        heading, -driverForward));
    }
  }

  private void startAutoDrive(Zone blueZone) {
    Pose start = Robot.follower.pose();
    Point startPoint = PedroPathingConverter.toPoint(start);
    Zone zone = Robot.toField(blueZone);
    if (zone.contains(startPoint)) {
      RobotLog.ii("MainTeleOp", "Autodrive skipped: robot at %s is already in zone at %s", start, zone.getPosition());
      return;
    }
    Point end = ZoneGoal.find(startPoint, zone, STOP_DEPTH);
    if (end == null) {
      RobotLog.ww("MainTeleOp", "Autodrive skipped: no point in zone at %s is reachable from %s", zone.getPosition(), start);
      return;
    }
    PathRoute route = Weaver.builder()
      .start(startPoint)
      .end(end)
      .obstacles(weaverConfig.obstacles)
      .build()
      .getPath();
    double forwardTurn = AngleUnit.normalizeRadians(route.getHeading(0) - start.heading());
    boolean reversed = Math.abs(forwardTurn) > Math.PI / 2;

    Path path = PedroPathingConverter.toPath(route);
    Robot.follower.follow(reversed ? path.reverseTangent() : path);
    autoDriving = true;
    leftStickOverrideReady = false;
    rightStickOverrideReady = false;
  }
}
