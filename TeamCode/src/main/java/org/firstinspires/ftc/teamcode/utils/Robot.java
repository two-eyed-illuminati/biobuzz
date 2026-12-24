package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.helpers.Controller;
import org.firstinspires.ftc.teamcode.utils.helpers.DualMotor;
import org.firstinspires.ftc.teamcode.utils.helpers.RobotBase;
import org.firstinspires.ftc.teamcode.utils.mechanism.ContinuousMotorMechanism;
import org.firstinspires.ftc.teamcode.utils.mechanism.MotorMechanism;
import org.firstinspires.ftc.teamcode.utils.mechanism.ServoMechanism;

//Allow configuration variables to be tuned without pushing code
//with FTC Dashboard (https://acmerobotics.github.io/ftc-dashboard/features#configuration-variables)
@Config
public class Robot extends RobotBase{
  //Constants
  public static double DRIVER_FORWARD_HEADING = Math.PI;
  public static Pose DEFAULT_START_POSE = new Pose(110, 132, 3 * Math.PI / 2);
  
  private static final double POLLEN_DEGREES_PER_TICK = 360.0 / 28.0;

  //Mechanisms
  public static ContinuousMotorMechanism cHub0;
  public static ContinuousMotorMechanism cHub1;
  public static ContinuousMotorMechanism cHub2;
  public static ContinuousMotorMechanism cHub3;
  public static ContinuousMotorMechanism eHub0;
  public static ContinuousMotorMechanism eHub1;
  public static ContinuousMotorMechanism eHub2;
  public static ContinuousMotorMechanism eHub3;
  public static ServoMechanism shotBlocker;
  public static ContinuousMotorMechanism fullTransfer;
  public static ContinuousMotorMechanism pollenShooter;

  public static void init(HardwareMap hardwareMap, Telemetry dsTelemetry, String opModeName){
    register(new Robot());
    RobotBase.init(hardwareMap, dsTelemetry, opModeName);
  }

  @Override
  protected void onInit(HardwareMap hardwareMap){
    if (!initialized){
    }
    cHub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m3"), 1, 100000);
    cHub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m4"), 1, 100000);
    eHub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m7"), 1, 100000);
    eHub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m8"), 1, 100000);

    shotBlocker = new ServoMechanism(hardwareMap.get(Servo.class, "blocker"), 0, 1, 0, 1, 115.0/60.0);

    fullTransfer = new ContinuousMotorMechanism(new DualMotor(cHub2.motor, eHub2.motor, true), 1, 100000);
    fullTransfer.motor.setDirection(DcMotorSimple.Direction.REVERSE);

    // The original Pollen tune uses encoder ticks per second.
    double scale = POLLEN_DEGREES_PER_TICK;
    Controller pollenController = new Controller(1.022, 0.005027 / scale, 0.09810 / scale, 0, 0.007503 / scale);
    pollenShooter = new ContinuousMotorMechanism(cHub3.motor, scale, 100000 * scale, pollenController);
  }

  @Override
  protected Pose startPose(){
    return DEFAULT_START_POSE;
  }
}
