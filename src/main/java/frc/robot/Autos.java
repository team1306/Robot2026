package frc.robot;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import badgerutils.networktables.LoggedNetworkTablesBuilder;
import badgerutils.triggers.AllianceTriggers;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.events.EventTrigger;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.commands.SafeAimAndShootCommand;
import frc.robot.commands.ShootOnTheMoveCommands;
import frc.robot.commands.ShooterCommands;
import frc.robot.controls.Controls;
import frc.robot.subsystems.booster.Booster;
import frc.robot.subsystems.deploy.Deploy;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.RebuiltUtils;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Autos {
  private static final Time SMALL_HOPPER_SHOOT_DURATION = Seconds.of(3);

  private final BooleanSupplier inAllianceZoneSupplier;

  private final Drive drive;
  private final Indexer indexer;
  private final Intake intake;
  private final Shooter shooter;
  private final Booster booster;
  private final Hood hood;
  private final Leds leds;
  private final Deploy deploy;

  private final Command sotmSmallHopperCommand;
  private final Command sotmUntilDoneCommand;
  private final Command shootSmallHopperCommand;
  private final Command shootUntilDoneCommand;
  private final Command spoolShooterCommand;
  private final Command intakeCommand;
  private final Command deployCommand;
  private final Command crunchCommand;

  // Prefer to construct autos lazily to save limited memory. Required with many auto files
  private final LoggedDashboardChooser<Auto> autoChooser;

  private final LoggedNetworkNumber autoWaitTime =
      new LoggedNetworkNumber("Autos/Auto Wait Seconds");

  private static final List<String> autoNames = AutoBuilder.getAllAutoNames();

  public Autos(
      Drive drive,
      Indexer indexer,
      Intake intake,
      Shooter shooter,
      Booster booster,
      Hood hood,
      Leds leds,
      Deploy deploy) {
    this.drive = drive;
    this.indexer = indexer;
    this.intake = intake;
    this.shooter = shooter;
    this.booster = booster;
    this.hood = hood;
    this.leds = leds;
    this.deploy = deploy;

    inAllianceZoneSupplier = () -> RebuiltUtils.isInAllianceZone(drive.getPose().getTranslation());

    deployCommand = deploy.deployCommand().asProxy();

    crunchCommand =
        deploy
            .crunchCommand()
            .withTimeout(1)
            .andThen(Commands.waitSeconds(1))
            .andThen(deploy.crunchCommand().withTimeout(1))
            .asProxy();

    sotmSmallHopperCommand =
        new ConditionalCommand(
            ShootOnTheMoveCommands.shootOnTheMoveAutoCommand(
                    drive,
                    shooter,
                    indexer,
                    deploy,
                    booster,
                    hood,
                    leds,
                    () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d(),
                    inAllianceZoneSupplier,
                    () -> false,
                    () -> false,
                    () -> true,
                    () -> false)
                .alongWith(intake.intakeUntilInterruptedCommand(1).asProxy())
                .withDeadline(Commands.waitTime(SMALL_HOPPER_SHOOT_DURATION)),
            Commands.none(),
            inAllianceZoneSupplier);

    sotmUntilDoneCommand =
        new ConditionalCommand(
            ShootOnTheMoveCommands.shootOnTheMoveAutoCommand(
                    drive,
                    shooter,
                    indexer,
                    deploy,
                    booster,
                    hood,
                    leds,
                    () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d(),
                    inAllianceZoneSupplier,
                    () -> false,
                    () -> false,
                    () -> true,
                    () -> false)
                .alongWith(intake.intakeUntilInterruptedCommand(1).asProxy()),
            Commands.none(),
            inAllianceZoneSupplier);

    spoolShooterCommand =
        ShooterCommands.shootAtDistanceCommand(
                shooter,
                () ->
                    Meters.of(
                        drive
                            .getPose()
                            .getTranslation()
                            .getDistance(RebuiltUtils.getCurrentHubLocation().toTranslation2d())),
                () -> ShooterCommands.HUB_SETPOINTS)
            .asProxy();

    intakeCommand =
        intake
            .intakeUntilInterruptedCommand(1)
            .asProxy()
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    shootUntilDoneCommand =
        new ConditionalCommand(
            new SafeAimAndShootCommand(
                drive,
                shooter,
                indexer,
                deploy,
                booster,
                hood,
                leds,
                () -> 0,
                () -> 0,
                () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d(),
                inAllianceZoneSupplier,
                () -> false,
                () -> false,
                () -> true,
                () -> false,
                () -> true),
            Commands.none(),
            inAllianceZoneSupplier);

    shootSmallHopperCommand =
        new ConditionalCommand(
                new SafeAimAndShootCommand(
                    drive,
                    shooter,
                    indexer,
                    deploy,
                    booster,
                    hood,
                    leds,
                    () -> 0,
                    () -> 0,
                    () -> RebuiltUtils.getCurrentHubLocation().toTranslation2d(),
                    inAllianceZoneSupplier,
                    () -> false,
                    () -> false,
                    () -> true,
                    () -> false,
                    () -> true),
                Commands.none(),
                inAllianceZoneSupplier)
            .withDeadline(Commands.waitTime(SMALL_HOPPER_SHOOT_DURATION));

    autoWaitTime.set(0);

    autoChooser = new LoggedDashboardChooser<>("Autos/Auto Chooser");

    autoChooser.addDefaultOption("None", new Auto("Empty", new InstantCommand()));

    for (String auto : autoNames) {
      autoChooser.addOption(auto, new Auto(auto, auto));
    }

    Controls.addPersistentTrigger(
        () ->
            LoggedNetworkTablesBuilder.createLoggedAutoResettingButton("Autos/Reset Odometry")
                .onTrue(new InstantCommand(this::resetAutoOdometry).ignoringDisable(true)));

    autoChooser.onChange(
        (Auto auto) -> {
          try {
            // Construct this auto to warm up the JSON parser and get all the paths into
            // PathPlanner's path cache.
            PathPlannerAuto pp_auto = new PathPlannerAuto(auto.autoName);
            DriverStation.reportWarning("Preloaded auto " + pp_auto.getName(), false);
          } catch (Exception e) {
            DriverStation.reportError("Error preloading auto " + auto.autoName, false);
          }
        });
    bindNamedCommands();
    bindEventMarkers();
  }

  public Command createCommandFromSelectedAuto() {
    Auto auto = autoChooser.get();
    return new WaitCommand(autoWaitTime.get())
        .andThen(
            auto.getCommand()
                .alongWith(
                    Commands.waitTime(Seconds.of(3))
                        .andThen(Commands.runOnce(() -> drive.setLowCurrentLimits()))))
        .andThen(Commands.print("Auto Complete"))
        .withName(auto.getName());
  }

  private void resetAutoOdometry() {
    Optional<PathPlannerAuto> autoOptional = autoChooser.get().getAuto();

    if (!DriverStation.isDisabled() || autoOptional.isEmpty()) return;

    Pose2d startingPosition = autoOptional.get().getStartingPose();

    drive.setPose(
        AllianceTriggers.isBlueAlliance()
            ? startingPosition
            : FlippingUtil.flipFieldPose(startingPosition));
  }

  private void bindNamedCommands() {
    NamedCommands.registerCommand("intake", intakeCommand);

    NamedCommands.registerCommand("deploy", deployCommand);

    NamedCommands.registerCommand("spool-shooter", spoolShooterCommand);

    NamedCommands.registerCommand("shoot-until-done", shootUntilDoneCommand);

    NamedCommands.registerCommand("shoot-small-hopper", shootSmallHopperCommand);

    NamedCommands.registerCommand("sotm-small-hopper", sotmSmallHopperCommand);

    NamedCommands.registerCommand("sotm-until-done", sotmUntilDoneCommand);

    NamedCommands.registerCommand("crunch", crunchCommand);

    NamedCommands.registerCommand("coast", Commands.runOnce(() -> drive.setCoastMode()));

    RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> drive.setBrakeMode()));
  }

  private void bindEventMarkers() {
    new EventTrigger("shoot-until-done")
        .onFalse(Commands.runOnce(() -> shootUntilDoneCommand.cancel()));

    new EventTrigger("intake").onFalse(Commands.runOnce(() -> intakeCommand.cancel()));

    new EventTrigger("shoot-small-hopper")
        .onFalse(Commands.runOnce(() -> shootSmallHopperCommand.cancel()));

    new EventTrigger("sotm-small-hopper")
        .onFalse(Commands.runOnce(() -> sotmSmallHopperCommand.cancel()));

    new EventTrigger("sotm-until-done")
        .onFalse(Commands.runOnce(() -> sotmUntilDoneCommand.cancel()));
  }

  public static final class Auto {
    private final String autoName;
    private final String name;
    private final Command command;

    public Auto(String name, String autoName) {
      this.command = new InstantCommand();
      this.name = name;
      this.autoName = autoName;
    }

    public Auto(String name, Command command) {
      this.command = command;
      this.name = name;
      this.autoName = null;
    }

    public String getName() {
      return name;
    }

    public Optional<PathPlannerAuto> getAuto() {
      if (autoName == null) return Optional.empty();
      if (!autoNames.contains(autoName)) return Optional.empty();

      return Optional.of(new PathPlannerAuto(autoName));
    }

    public Command getCommand() {
      if (autoName != null) {
        return new PathPlannerAuto(autoName);
      } else if (command != null) {
        return command;
      }
      return new InstantCommand();
    }
  }
}
