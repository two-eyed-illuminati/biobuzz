package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import com.skeletonarmy.marrow.weaver.PathRoute;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.utils.TeleOpMode;
import org.firstinspires.ftc.teamcode.utils.Robot;
import org.firstinspires.ftc.teamcode.utils.WeaverConfig;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTeleOp extends TeleOpMode {
  private static final double HIVE_CENTER_SPACING = 96;
  private static final double SHOOT_X = 82;
  private static final Pose RIGHT_HIVE_SHOOT_POSE = new Pose(SHOOT_X, 70.75 + HIVE_CENTER_SPACING / 2, 0);
  private static final Pose LEFT_HIVE_SHOOT_POSE = new Pose(SHOOT_X, 70.75 - HIVE_CENTER_SPACING / 2, 0);
  private static final double STICK_DEADBAND = 0.1;

  private final WeaverConfig weaverConfig = new WeaverConfig();
  private boolean autoDriving = false;
  private boolean leftStickOverrideReady = false;
  private boolean rightStickOverrideReady = false;

  @Override
  protected void onLoop() {
    if (gamepad1.xWasPressed()) {
      telemetry.addLine("Autodrive Left Triggered");
      startAutoDrive(LEFT_HIVE_SHOOT_POSE);
    }
    if (gamepad1.bWasPressed()) {
      telemetry.addLine("Autodrive Right Triggered");
      startAutoDrive(RIGHT_HIVE_SHOOT_POSE);
    }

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

  private void startAutoDrive(Pose blueTarget) {
    Pose start = Robot.follower.pose();
    PathRoute route = Weaver.builder()
      .start(PedroPathingConverter.toPoint(start))
      .end(PedroPathingConverter.toPoint(Robot.toField(blueTarget)))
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
