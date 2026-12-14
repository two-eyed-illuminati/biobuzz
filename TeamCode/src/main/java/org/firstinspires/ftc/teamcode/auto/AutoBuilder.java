package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import org.firstinspires.ftc.teamcode.auto.utils.OptimizedPaths;
import org.firstinspires.ftc.teamcode.auto.vis.AutoPlan;
import org.firstinspires.ftc.teamcode.utils.Robot;

import java.util.ArrayList;
import java.util.List;

public class AutoBuilder {
  public static class GoToSideFlower {
    public Pose endPose = new Pose(118.56, 94.57, Math.toRadians(0));
    public List<Zone> extraBlocks = new ArrayList<>();
  }

  public AutoBuilder goToSideFlower() {
    GoToSideFlower config = new GoToSideFlower();
    return goToSideFlower(config);
  }

  public AutoBuilder goToSideFlower(GoToSideFlower config) {
    return optimizedPath(config.endPose, config.extraBlocks);
  }

  public static class GoToHiveFlower {
    public Pose endPose = new Pose(94.57, 23.04, Math.toRadians(270));
    public List<Zone> extraBlocks = new ArrayList<>();
  }

  public AutoBuilder goToHiveFlower() {
    GoToHiveFlower config = new GoToHiveFlower();
    return goToHiveFlower(config);
  }

  public AutoBuilder goToHiveFlower(GoToHiveFlower config) {
    return optimizedPath(config.endPose, config.extraBlocks);
  }

  public static class IntakeFromFlower {
    public double forwardDistance = 12.0;
    public double intakeWaitTime = 1000.0;
  }

  public AutoBuilder intakeFromFlower() {
    IntakeFromFlower config = new IntakeFromFlower();
    return intakeFromFlower(config);
  }

  public AutoBuilder intakeFromFlower(IntakeFromFlower config) {
    return then(drive(line(currentPose,
      currentPose.compose(new Pose(config.forwardDistance, 0))
    ).constant(currentPose.heading())
    )).then(waitMs(config.intakeWaitTime)
    ).then(drive(
      line(currentPose,
        currentPose.compose(new Pose(-config.forwardDistance, 0))
      ).constant(currentPose.heading())
      ));
  }

  //Boilerplate below
  public Follower follower;
  public List<Command> commands = new ArrayList<>();
  public AutoPlan plan = new AutoPlan();
  public Pose currentPose;
  public Pose startPose;
  public final List<Zone> nextCommandBlocks = new ArrayList<>();

  public AutoBuilder() {
    this(null);
  }

  public AutoBuilder(Follower follower) {
    this.follower = follower;
  }

  public AutoBuilder startAt(Pose bluePose) {
    currentPose = Robot.toField(bluePose);
    startPose = currentPose;
    plan.startAt(currentPose);
    if (follower != null) follower.setPose(currentPose);
    return this;
  }

  public AutoBuilder then(Command command) {
    commands.add(command);
    return advance(plan.add(command));
  }

  public static Zone CENTERLINE_BLOCK = new PolygonZone(new Point(68, 70), 2, 140);

  public AutoBuilder pathNextOutside() {
    nextCommandBlocks.add(new PolygonZone(new Point(80, 70), 12, 2));
    return this;
  }

  public AutoBuilder pathNextInside() {
    nextCommandBlocks.add(new PolygonZone(new Point(120, 70), 24, 2));
    return this;
  }
  
  // Optimize the shortest-time path to the pose
  public AutoBuilder optimizedPath(Pose bluePose) {
    return optimizedPath(bluePose, new ArrayList<>());
  }

  public AutoBuilder optimizedPath(Pose bluePose, List<Zone> extraBlueObstacles) {
    List<Zone> extraObstacles = new ArrayList<>();
    extraObstacles.add(CENTERLINE_BLOCK);
    for (Zone obstacle : nextCommandBlocks) extraObstacles.add(Robot.toField(obstacle));
    nextCommandBlocks.clear();
    for (Zone obstacle : extraBlueObstacles) extraObstacles.add(Robot.toField(obstacle));
    Pose end = Robot.toField(bluePose);
    return then(drive(OptimizedPaths.get(currentPose, end, extraObstacles,
      follower == null ? plan.pp::warnFallback : null)));
  }

  public AutoBuilder then(Command command, double simSeconds) {
    commands.add(command);
    return advance(plan.add(command, simSeconds));
  }

  private AutoBuilder advance(Pose end) {
    if (end != null) currentPose = end;
    return this;
  }

  public Command build() {
    return sequential(commands.toArray(new Command[0]));
  }

  public String buildPp() {
    return plan.buildPp();
  }

  public Command drive(Path path) {
    return plan.register(follower == null ? Command.build() : follow(follower, path), path);
  }

  public enum Shape { LINE, CURVE }

  public static Pose CENTER = new Pose(70.75, 70.75, 0);

  private static double angleDistance(double a, double b) {
    return Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
  }
}
