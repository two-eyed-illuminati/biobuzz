package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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
  //ex: public static DcMotorEx shooter;
  public static ContinuousMotorMechanism c_hub0;
  public static ContinuousMotorMechanism c_hub1;
  public static ContinuousMotorMechanism c_hub2;
  public static ContinuousMotorMechanism c_hub3;
  public static ContinuousMotorMechanism e_hub0;
  public static ContinuousMotorMechanism e_hub1;
  public static ContinuousMotorMechanism e_hub2;
  public static ContinuousMotorMechanism e_hub3;
  public static ContinuousMotorMechanism fullTransfer;

  public static void init(HardwareMap hardwareMap, Telemetry dsTelemetry, String opModeName){
    register(new Robot());
    RobotBase.init(hardwareMap, dsTelemetry, opModeName);
  }

  @Override
  protected void onInit(HardwareMap hardwareMap){
    if (!initialized){
      //ex: shooter = hardwareMap.get(DcMotorEx.class, "shooter");
      // DcMotorEx pollenShooterMotor = hardwareMap.get(DcMotorEx.class, "pollenShooter");
      c_hub0 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m1"), 1, 100000);
      c_hub1 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m2"), 1, 100000);
      c_hub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m3"), 1, 100000);
      c_hub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m4"), 1, 100000);
      e_hub0 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m5"), 1, 100000);
      e_hub1 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m6"), 1, 100000);
      e_hub2 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m7"), 1, 100000);
      e_hub3 = new ContinuousMotorMechanism(hardwareMap.get(DcMotorEx.class, "m8"), 1, 100000);

      fullTransfer = new ContinuousMotorMechanism(new DualMotor(c_hub2.motor, e_hub2.motor, true), 1, 100000);
    }
    fullTransfer.motor.setDirection(DcMotorSimple.Direction.FORWARD);
    //A DualMotor built with motor2Reversed = true needs shooter.setDirection(FORWARD/REVERSE) here, or its motors will fight each other
    //Direction, Run Mode, etc. are reset by the FTC SDK every OpMode, so you must set it again even if the robot was initialized
  }

  @Override
  protected Pose startPose(){
    return DEFAULT_START_POSE;
  }
}
