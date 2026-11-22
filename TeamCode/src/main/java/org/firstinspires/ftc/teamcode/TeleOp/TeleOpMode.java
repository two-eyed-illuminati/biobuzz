package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.utils.Robot;

public abstract class TeleOpMode extends OpMode {
  @Override
  public final void init() {
    Robot.init(hardwareMap, telemetry);
  }

  @Override
  public final void init_loop() {
    Robot.initLoop(gamepad1);
    Robot.follower.setPose(new Pose(110, 132, 3*Math.PI/2));
  }

  @Override
  public final void loop() {
    Robot.loop();
    onLoop();
    Robot.telemetry.update();
    Scheduler.execute();
  }

  @Override
  public final void stop() {
    Scheduler.reset();
  }

  protected void onLoop() {
  }
}
