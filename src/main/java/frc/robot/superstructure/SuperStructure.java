package frc.robot.superstructure;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.subsystems.booster.Booster;
import frc.robot.subsystems.deploy.Deploy;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.RebuiltUtils;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {
  private final Drive drive;
  private final Intake intake;
  private final Indexer indexer;
  private final Shooter shooter;
  private final Hood hood;
  private final Booster booster;
  private final Deploy deploy;
  private final Leds leds;

  private SuperStates currentState;

  public SuperStructure(
      Drive drive,
      Intake intake,
      Indexer indexer,
      Shooter shooter,
      Hood hood,
      Booster booster,
      Deploy deploy,
      Leds leds) {
    this.drive = drive;
    this.intake = intake;
    this.indexer = indexer;
    this.shooter = shooter;
    this.hood = hood;
    this.booster = booster;
    this.deploy = deploy;
    this.leds = leds;
  }

  public void ChangedState(SuperStates state) {
    currentState = state;
    Logger.recordOutput("Superstate", state);

    switch (state) {
      case SHOOTING:
        setShooting();
        break;
      case INTAKING:
        setIntakingState();
        break;
      default:
        setNeutralState();
        break;
    }
  }

  private void setShooting() {
    Command shootCommand =
        new ConditionalCommand(
            ShootCommands.scoreCommand(
                drive, shooter, indexer, booster, hood, leds, () -> 0, () -> 0),
            ShootCommands.passCommand(
                drive, shooter, indexer, booster, hood, leds, () -> 0, () -> 0),
            () -> RebuiltUtils.isInAllianceZone(drive.getPose().getTranslation()));
    
    schedule(Commands.sequence(Commands.waitSeconds(1), deploy.crunchCommand()));
    schedule(shootCommand);

    cancelCommand(intake);
  }

  private void setIntakingState() {
    schedule(intake.intakeUntilInterruptedCommand(1));

    // For this example, pretend each subsystem has a default command
    indexer.getCurrentCommand().cancel();
    shooter.getCurrentCommand().cancel();
    booster.getCurrentCommand().cancel();
    deploy.getCurrentCommand().cancel();
    leds.getCurrentCommand().cancel();
  }

  private void setNeutralState() {
    // For this example, pretend each subsystem has a default command
    intake.getCurrentCommand().cancel();
    indexer.getCurrentCommand().cancel();
    shooter.getCurrentCommand().cancel();
    booster.getCurrentCommand().cancel();
    deploy.getCurrentCommand().cancel();
    leds.getCurrentCommand().cancel();
  }

  public static void schedule(Command command) {
    for (Subsystem subsystem : command.getRequirements()) {
      if (subsystem.getCurrentCommand() != command) {
        CommandScheduler.getInstance().schedule(command);
        return;
      }
    }
  }

  public static void cancelCommand(Subsystem subsystem) {
    Command current = subsystem.getCurrentCommand();

    if (current != subsystem.getDefaultCommand()) CommandScheduler.getInstance().cancel(current);
  }

  public enum SuperStates {
    NEUTRAL,
    INTAKING,
    SHOOTING,
    SHOOTING_WHILE_INTAKING,
  }
}
