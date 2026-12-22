package org.firstinspires.ftc.teamcode.utils.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
  public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
      c.frontLeftName.set("fl");
      c.frontRightName.set("fr");
      c.backLeftName.set("bl");
      c.backRightName.set("br");
      c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
      c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
      c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
      c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
  });
  public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
      c.name.set("pinpoint");
      c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
      c.xPodOffset.set(0.13904313652717132);
      c.yPodOffset.set(-3.733005860017092);
      c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
      c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
      c.globalDistanceUnit.set(DistanceUnit.INCH);
      c.offsetUnits.set(DistanceUnit.INCH);
  });
  public static ForesightConfig foresightConfig = new ForesightConfig(
          c -> {
              Controller primaryTranslationalForward = Controller.proportional(0.4882276582474527);
              Controller secondaryTranslationalForward = Controller.proportional(0.18038707403913962);
              Controller primaryTranslationalLateral = Controller.proportional(5.144065159651554);
              Controller secondaryTranslationalLateral = Controller.proportional(1.9005946245386944);

              c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
              c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

              c.coast.set(Controller.proportionalFeedforward(0.01587185999414502));
              c.brake.set(Controller.proportionalFeedforward(0.013491080995023266));

              c.headingFeedback.set(Controller.proportional(6.507109884903907));
              c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056492568493431906, 0.00598767709165558));

              c.linearBrakeCoefficients.set(Matrix.diag(0.11033166991460737, 0.12179607304514606));
              c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018593364727369055, 7.523373015976882E-4));

              c.maxAchievableForwardVelocity.set(62.757220862526296);
              c.maxAchievableStrafeVelocity.set(37.491528966959855);
              c.naturalForwardDeceleration.set(36.64788327337354);
              c.naturalStrafeDeceleration.set(44.09026468894907);
          }
  );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}