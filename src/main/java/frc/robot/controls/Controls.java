package frc.robot.controls;

import badgerutils.networktables.LoggedNetworkTablesBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.booster.Booster;
import frc.robot.subsystems.deploy.Deploy;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.fueldetection.FuelDetection;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.vision.Vision;
import java.util.EnumMap;
import java.util.HashSet;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class Controls {

  // ============================== CONTROLLERS ===================================
  private final CommandXboxController driverController;
  private final CommandXboxController operatorController;

  private final EnumMap<ControlStates, ControllerMapping> mappings =
      new EnumMap<>(ControlStates.class);

  private ControlStates currentState = ControlStates.OUTREACH;

  private static final Set<Supplier<Trigger>> persistentTriggers = new HashSet<>();

  public Controls(
      Drive drivetrain,
      Intake intake,
      Shooter shooter,
      Indexer indexer,
      Booster booster,
      Hood hood,
      FuelDetection fuelDetection,
      Leds leds,
      Deploy deploy,
      Vision vision) {
    DriverStation.silenceJoystickConnectionWarning(true);
    driverController = new CommandXboxController(0);
    operatorController = new CommandXboxController(1);

    mappings.put(
        ControlStates.COMPETITION,
        new CompetitionControllerMapping(
            driverController,
            operatorController,
            drivetrain,
            intake,
            shooter,
            indexer,
            booster,
            hood,
            fuelDetection,
            leds,
            deploy));
    mappings.put(
        ControlStates.SYSID,
        new SysIdControllerMapping(driverController, operatorController, drivetrain));
    mappings.put(
        ControlStates.CLEANING,
        new CleaningControllerMapping(
            driverController, operatorController, intake, indexer, shooter, booster));
    mappings.put(
        ControlStates.OUTREACH,
        new OutreachControllerMapping(
            driverController,
            operatorController,
            drivetrain,
            intake,
            shooter,
            deploy,
            indexer,
            booster,
            hood,
            vision));

    mappings.put(
        ControlStates.SHOOTER_TESTING,
        new ShooterTestingControllerMapping(
            driverController,
            operatorController,
            drivetrain,
            intake,
            shooter,
            indexer,
            deploy,
            booster,
            hood));

    Consumer<Enum<ControlStates>> onChange =
        (nextState) -> {
          ControlStates actualState = (ControlStates) nextState;
          if (!mappings.containsKey(actualState)) {
            System.out.println("Invalid State: " + actualState);
            return;
          }
          mappings.get(currentState).clear();
          mappings.get(actualState).bind();

          persistentTriggers.forEach(Supplier::get);
          currentState = actualState;
        };

    LoggedNetworkTablesBuilder.createSelectorFromEnum(
        "Controls/Controller Mode", ControlStates.class, ControlStates.OUTREACH, onChange);
  }

  public static void addPersistentTrigger(Supplier<Trigger> triggerSupplier) {
    persistentTriggers.add(triggerSupplier);
  }
}
