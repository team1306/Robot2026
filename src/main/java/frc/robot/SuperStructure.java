package frc.robot;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.booster.Booster;
import frc.robot.subsystems.deploy.Deploy;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.shooter.Shooter;

public class SuperStructure {
  private final Drive drive;
  private final Intake intake;
  private final Indexer indexer;
  private final Shooter shooter;
  private final Booster booster;
  private final Deploy deploy;
  private final Leds leds;

  private SuperStates currentState;
  
  public SuperStructure(Drive drive, Intake intake, Indexer indexer, Shooter shooter, Booster booster, Deploy deploy, Leds leds) {
    this.drive = drive;
    this.intake = intake;
    this.indexer = indexer;
    this.shooter = shooter;
    this.booster = booster;
    this.deploy = deploy;
    this.leds = leds;
  }

  public void ChangedState(SuperStates state) {
    currentState = state;
    Logger.recordOutput("Superstate", state);

    switch (state) {
      case INTAKING: setIntakingState(); break;
      default: setNeutralState(); break;
    }
  }

  private void setIntakingState() {
    // Is all this stuff supposed to be passed into the SuperStructure constructor, or am I doing something wrong?
    DriveCommands.joystickDriveCommand(drive, null, null, null, null, null); 

    CommandScheduler.getInstance().schedule(intake.intakeUntilInterruptedCommand(1));

    // For this example, pretend each subsystem has a default command
    indexer.getCurrentCommand().cancel();
    shooter.getCurrentCommand().cancel();
    booster.getCurrentCommand().cancel();
    deploy.getCurrentCommand().cancel();
    leds.getCurrentCommand().cancel();
  }

  private void setNeutralState() {
    // Is all this stuff supposed to be passed into the SuperStructure constructor, or am I doing something wrong?
    DriveCommands.joystickDriveCommand(drive, null, null, null, null, null); 

    // For this example, pretend each subsystem has a default command
    intake.getCurrentCommand().cancel();
    indexer.getCurrentCommand().cancel();
    shooter.getCurrentCommand().cancel();
    booster.getCurrentCommand().cancel();
    deploy.getCurrentCommand().cancel();
    leds.getCurrentCommand().cancel();
  }
  
  public enum SuperStates {
    NEUTRAL,
    INTAKING,
    SHOOTING,
    SHOOTING_WHILE_INTAKING,
  }
}
