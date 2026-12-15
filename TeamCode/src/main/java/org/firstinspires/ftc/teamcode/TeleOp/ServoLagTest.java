package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.utils.TeleOpMode;
import org.firstinspires.ftc.teamcode.utils.Robot;

@Config
@TeleOp(name = "Servo Lag Test", group = "Tuning")
public class ServoLagTest extends TeleOpMode {
  public static String SERVO_NAME = "turret";
  public static double CENTER = 0.5;
  public static boolean REVERSE = false;
  private static final String TAG = "ServoLagTest";
  private static final double FULL_TRAVEL_DEG = 5 * 360.0 / 4;
  private static final double LIMIT_DEG = 90;
  private static final double TURN_LIMIT_DEG = 65;

  private ServoImplEx servo;
  private double center;
  private double direction;
  private double referenceDeg;
  private double turnPower = 0.23;
  private int leadMs;
  private int samples;
  private int clipped;
  private boolean armed;

  @Override
  protected void onLoop() {
    if (Robot.follower == null) {
      Robot.telemetry.addLine("Missing drivetrain or localizer");
      return;
    }
    double heading = Math.toDegrees(Robot.pose.heading());
    double rate = Math.toDegrees(Robot.follower.velocity().omega);
    int turn = (gamepad1.left_bumper ? 1 : 0) - (gamepad1.right_bumper ? 1 : 0);
    boolean start = gamepad1.aWasPressed();
    if (!Double.isFinite(heading) || !Double.isFinite(rate) || gamepad1.b) {
      drive(0);
      if (armed) RobotLog.ww(TAG, "Disarmed: B=%b heading=%f rate=%f", gamepad1.b, heading, rate);
      armed = false;
      return;
    }
    if (!armed) {
      drive(0);
      Robot.telemetry.addData("Setup", "%s center %.3f reverse %b", SERVO_NAME, CENTER, REVERSE);
      Robot.telemetry.addLine("Release bumpers, press A to center and lock heading");
      if (!start || gamepad1.left_bumper || gamepad1.right_bumper || Math.abs(rate) > 3) return;
      center = CENTER;
      direction = REVERSE ? -1 : 1;
      double margin = LIMIT_DEG / FULL_TRAVEL_DEG;
      if (!(center >= margin && center <= 1 - margin)) {
        Robot.telemetry.addLine("Invalid center for +/-90 deg travel");
        RobotLog.ww(TAG, "Invalid center %f", center);
        return;
      }
      servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
      servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
      servo.setPosition(center);
      referenceDeg = heading;
      armed = true;
      RobotLog.ii(TAG, "servo=%s center=%.3f sign=%.0f travel=%.0f heading=%.1f power=%.2f lead=%dms",
          SERVO_NAME, center, direction, FULL_TRAVEL_DEG, heading, turnPower, leadMs);
      return;
    }

    if (gamepad1.dpadUpWasPressed()) leadMs = Math.min(250, leadMs + 5);
    if (gamepad1.dpadDownWasPressed()) leadMs = Math.max(0, leadMs - 5);
    if (gamepad1.dpadRightWasPressed()) turnPower = Math.min(0.40, turnPower + 0.01);
    if (gamepad1.dpadLeftWasPressed()) turnPower = Math.max(0.05, turnPower - 0.01);

    double rotation = AngleUnit.normalizeDegrees(heading - referenceDeg);
    double target = -rotation - rate * leadMs / 1000.0;
    double command = Range.clip(target, -LIMIT_DEG, LIMIT_DEG);
    boolean atLimit = turn * rotation >= TURN_LIMIT_DEG;
    drive(atLimit ? 0 : turn * turnPower);
    servo.setPosition(center + direction * command / FULL_TRAVEL_DEG);
    samples++;
    if (command != target) clipped++;

    Robot.telemetry.addLine("Hold LB / RB to turn. Release to stop. B disarms.");
    Robot.telemetry.addData("Lead (up/down)", "%d ms", leadMs);
    Robot.telemetry.addData("Power (left/right)", "%.2f", turnPower);
    Robot.telemetry.addData("Turn rate", "%.1f deg/s", rate);
    Robot.telemetry.addData("Robot / servo command", "%.1f / %.1f deg", rotation, command);
    if (atLimit) Robot.telemetry.addLine("Travel limit. Turn the other way.");
    if (command != target) Robot.telemetry.addLine("Servo clipped. Ignore this pass.");
  }

  private void drive(double power) {
    Robot.follower.manual(ManualDrive.fieldCentric(0, 0, power, 0, 0));
  }

  @Override
  protected void onStop() {
    if (Robot.follower != null) drive(0);
    RobotLog.ii(TAG, "lead=%dms power=%.2f samples=%d clipped=%d", leadMs, turnPower, samples, clipped);
  }
}
