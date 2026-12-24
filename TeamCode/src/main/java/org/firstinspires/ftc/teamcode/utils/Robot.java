package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.helpers.Controller;
import org.firstinspires.ftc.teamcode.utils.helpers.DualMotor;
import org.firstinspires.ftc.teamcode.utils.helpers.RobotBase;
import org.firstinspires.ftc.teamcode.utils.mechanism.ContinuousMotorMechanism;
import org.firstinspires.ftc.teamcode.utils.mechanism.MotorMechanism;

//Allow configuration variables to be tuned without pushing code
//with FTC Dashboard (https://acmerobotics.github.io/ftc-dashboard/features#configuration-variables)
@Config
public class Robot extends RobotBase{
  //Constants
  public static double DRIVER_FORWARD_HEADING = Math.PI;
  public static Pose DEFAULT_START_POSE = new Pose(110, 132, 3 * Math.PI / 2);
  
  //Mechanisms
  public static ContinuousMotorMechanism shooter;
  public static ContinuousMotorMechanism cHub0;
  public static ContinuousMotorMechanism cHub1;
  public static ContinuousMotorMechanism cHub2;
  public static ContinuousMotorMechanism cHub3;
  public static ContinuousMotorMechanism eHub0;
  public static ContinuousMotorMechanism eHub1;
  public static ContinuousMotorMechanism eHub2;
  public static ContinuousMotorMechanism eHub3;
  public static ContinuousMotorMechanism fullTransfer;
  public static ContinuousMotorMechanism pollenShooter;

  public static void init(HardwareMap hardwareMap, Telemetry dsTelemetry, String opModeName){
    register(new Robot());
    RobotBase.init(hardwareMap, dsTelemetry, opModeName);
  }

  @Override
  protected void onInit(HardwareMap hardwareMap){
    DcMotorEx outtake = hardwareMap.tryGet(DcMotorEx.class, "outtake");
    DcMotorEx outtake2 = hardwareMap.tryGet(DcMotorEx.class, "outtake2");
    shooter = null;
    if ((outtake == null) != (outtake2 == null)) {
      throw new IllegalArgumentException("Configure both outtake and outtake2 for the dual shooter");
    }
    if (outtake != null) {
      DcMotorEx shooterMotor = new DualMotor(outtake, outtake2, true);
      shooter = new ContinuousMotorMechanism(shooterMotor, 360.0/28.0, 36000, new Controller(1.175, 0.0003528, 0.008316, 0.000));
      shooter.motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    if (shooter != null && hardwareMap.tryGet(DcMotorEx.class, "m3") == null) {
      cHub2 = cHub3 = eHub2 = eHub3 = fullTransfer = pollenShooter = null;
      RobotLog.ii("Robot", "Dual shooter only: m3 absent, transfer and pollen shooter disabled");
      return;
    }
    cHub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m3"), 1, 100000);
    cHub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m4"), 1, 100000);
    eHub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m7"), 1, 100000);
    eHub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m8"), 1, 100000);

    fullTransfer = new ContinuousMotorMechanism(new DualMotor(cHub2.motor, eHub2.motor, true), 1, 100000);
    fullTransfer.motor.setDirection(DcMotorSimple.Direction.REVERSE);

    pollenShooter = new ContinuousMotorMechanism(cHub3.motor, 1, 100000, new Controller(1.022, 0.005027, 0.09810, 0.000, 0.007503));
  }

  @Override
  protected Pose startPose(){
    return DEFAULT_START_POSE;
  }
}
