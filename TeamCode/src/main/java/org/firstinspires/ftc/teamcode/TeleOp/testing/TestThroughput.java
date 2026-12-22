package org.firstinspires.ftc.teamcode.TeleOp.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.utils.TestMechanismOpMode;
import org.firstinspires.ftc.teamcode.utils.Robot;

//"Test pollenShooter" controls, plus left stick Y sets the full transfer power
@TeleOp(name = "Test Throughput", group = "Test")
public class TestThroughput extends TestMechanismOpMode {
  public TestThroughput() {
    super("pollenShooter");
  }

  @Override
  protected void onLoop() {
    super.onLoop();
    Robot.fullTransfer.motor.setPower(-gamepad1.left_stick_y);
    Robot.telemetry.addData("Transfer power", Robot.fullTransfer.motor.getPower());
  }
}
