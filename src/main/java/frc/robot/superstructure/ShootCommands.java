package frc.robot.superstructure;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.commands.DriveAtAngleCommand;
import frc.robot.commands.GuardedCommand;
import frc.robot.commands.ShooterCommands;
import frc.robot.commands.ShooterCommands.ShooterSetpoint;
import frc.robot.subsystems.booster.Booster;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.LocationUtils;
import frc.robot.util.RebuiltUtils;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class ShootCommands {
  private static final double BOOSTER_SPEED = 0.5;

  /** Requires Drive, Shooter, Indexer, Booster, Hood, Leds */
  public static Command passCommand(
      Drive drive,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      Leds leds,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {
    Rotation2d angleTolerance = Constants.Tolerances.PASSING_ANGLE_TOLERANCE;
    Supplier<Translation2d> target = () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d();

    return shootOnTheMoveCommand(
        drive,
        shooter,
        indexer,
        booster,
        hood,
        leds,
        xSupplier,
        ySupplier,
        target,
        angleTolerance,
        ShooterCommands.HUB_SETPOINTS,
        getDriveAngleCondition(drive, target, angleTolerance));
  }

  /** Requires Drive, Shooter, Indexer, Booster, Hood, Leds */
  public static Command scoreCommand(
      Drive drive,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      Leds leds,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {
    Rotation2d angleTolerance = Constants.Tolerances.SCORING_ANGLE_TOLERANCE;
    Supplier<Translation2d> target = () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d();

    return shootOnTheMoveCommand(
        drive,
        shooter,
        indexer,
        booster,
        hood,
        leds,
        xSupplier,
        ySupplier,
        target,
        angleTolerance,
        ShooterCommands.HUB_SETPOINTS,
        getDriveAngleCondition(drive, target, angleTolerance),
        getHubActiveCondition(),
        getRangeCondition(drive, target),
        getShooterVelocityCondition(shooter, Constants.Tolerances.NORMAL_SPEED_TOLERANCE));
  }

  public static Command shootOnTheMoveCommand(
      Drive drive,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      Leds leds,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Translation2d> target,
      Rotation2d rotationTolerance,
      ShooterSetpoint[] setpoints,
      BooleanSupplier... conditions) {
    return aimAndShootCommand(
        drive,
        shooter,
        indexer,
        booster,
        hood,
        leds,
        xSupplier,
        ySupplier,
        () -> calculateLeadTarget(drive, target, () -> setpoints),
        rotationTolerance,
        setpoints,
        conditions);
  }

  /** Requires Drive, Shooter, Indexer, Booster, Hood, Leds */
  public static Command aimAndShootCommand(
      Drive drive,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      Leds leds,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Translation2d> target,
      Rotation2d rotationTolerance,
      ShooterSetpoint[] setpoints,
      BooleanSupplier... conditions) {

    return Commands.parallel(
        driveAimLockedCommand(drive, xSupplier, ySupplier, target, true),
        safeShootCommand(
            drive,
            shooter,
            indexer,
            booster,
            hood,
            leds,
            target,
            rotationTolerance,
            setpoints,
            conditions));
  }

  // not sure how I feel about this one. It uses a command format not supported by V3
  /** Requires Drive */
  public static Command driveAimLockedCommand(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Translation2d> target,
      boolean isBackward) {

    Command driveAtAngleCommand =
        new DriveAtAngleCommand(
            drive,
            xSupplier,
            ySupplier,
            () ->
                LocationUtils.getDirectionToLocation(drive.getPose().getTranslation(), target.get())
                    .plus(isBackward ? Rotation2d.k180deg : Rotation2d.kZero));

    return driveAtAngleCommand;
  }

  /** Requires Shooter, Indexer, Booster, Hood, Leds */
  public static Command safeShootCommand(
      Drive drive,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      Leds leds,
      Supplier<Translation2d> target,
      Rotation2d rotationTolerance,
      ShooterSetpoint[] setpoints,
      BooleanSupplier... conditions) {

    Command guardedIndexerCommand =
        new GuardedCommand(
            Commands.waitUntil(
                    getShooterVelocityCondition(
                        shooter, Constants.Tolerances.INITIAL_SPEED_TOLERANCE))
                .andThen(indexer.indexUntilCancelledCommand(1)),
            conditions);

    Supplier<Distance> distanceToTarget =
        () -> Meters.of(drive.getPose().getTranslation().getDistance(target.get()));

    Command shootAtDistanceCommand =
        ShooterCommands.shootAtDistanceCommand(shooter, distanceToTarget, () -> setpoints)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    Command boosterCommand =
        booster
            .boostCommand(BOOSTER_SPEED)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    Command hoodCommand =
        hood.angleFromDistance(distanceToTarget, () -> setpoints)
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);

    // LED code is chopped so im not including it
    // conditions.whileTrue(
    //     Commands.runEnd(
    //         () -> leds.isInShootingTolerance = true, () -> leds.isInShootingTolerance = false));
    // isShooting.whileTrue(
    //     Commands.runEnd(() -> leds.isShooting = true, () -> leds.isShooting = false));

    return Commands.parallel(
        shootAtDistanceCommand, guardedIndexerCommand, boosterCommand, hoodCommand);
  }

  private static Translation2d calculateLeadTarget(
      Drive drive, Supplier<Translation2d> target, Supplier<ShooterSetpoint[]> setpoints) {
    Translation2d robotPos = drive.getPose().getTranslation();
    Translation2d targetPos = target.get();

    ChassisSpeeds fieldSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(drive.getChassisSpeeds(), drive.getRotation());
    Translation2d velocityVec =
        new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);

    Distance distance = LocationUtils.getDistanceToLocation(robotPos, targetPos);
    Time timeOfFlight = ShooterCommands.interpolateSetpoints(setpoints.get(), distance).time();
    Translation2d aimPoint = new Translation2d();

    for (int i = 0; i < 20; i++) {

      Translation2d motionOffset = velocityVec.times(timeOfFlight.in(Seconds));

      aimPoint = targetPos.minus(motionOffset);

      Distance newDistance = LocationUtils.getDistanceToLocation(aimPoint, robotPos);
      timeOfFlight = ShooterCommands.interpolateSetpoints(setpoints.get(), newDistance).time();
    }

    Logger.recordOutput("ShootOnTheMove/Target", new Pose2d(aimPoint, Rotation2d.kZero));

    return aimPoint;
  }

  private static BooleanSupplier getShooterVelocityCondition(
      Shooter shooter, AngularVelocity tolerance) {
    return shooter.isAtRequestedSpeed(tolerance);
  }

  private static BooleanSupplier getDriveAngleCondition(
      Drive drive, Supplier<Translation2d> target, Rotation2d tolerance) {
    return () -> drive.isLocked(drive, target.get(), true, tolerance);
  }

  private static BooleanSupplier getHubActiveCondition() {
    return () -> RebuiltUtils.isHubActiveOffset(2, 2);
  }

  private static BooleanSupplier getRangeCondition(Drive drive, Supplier<Translation2d> target) {
    return () -> drive.fartherThan(target.get(), Constants.Tolerances.MINIMUM_SHOT_DISTANCE);
  }
}
