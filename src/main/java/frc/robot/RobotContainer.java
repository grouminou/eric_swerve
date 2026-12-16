package frc.robot;

import frc.robot.commands.CommandeConduiteTeleop;
import frc.robot.subsystems.*;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;

import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import edu.wpi.first.wpilibj2.command.StartEndCommand;

public class RobotContainer {

  // ===== Subsystems =====
  private final DriveSubsystem subsystemConduite = new DriveSubsystem();

  private final ClimberSubsystem subsystemGrimpeur = new ClimberSubsystem();
  private final IntakeSubsystem subsystemRamasseur = new IntakeSubsystem();
  private final IndexerSubsystem subsystemConvoyeur = new IndexerSubsystem();
  private final ShooterSubsystem subsystemCanon = new ShooterSubsystem();

  // ===== Manette =====
  private final XboxController manettePilote =
      new XboxController(Constants.OI.PORT_MANETTE_PILOTE);

  public RobotContainer() {

    subsystemConduite.setDefaultCommand(
        new CommandeConduiteTeleop(
            subsystemConduite,
            manettePilote,
            false   // ROBOT RELATIVE
        )
    );

    configurerBindingsAtelier();
  }

  private void configurerBindingsAtelier() {

    // A (hold) : ramasseur IN + convoyeur AVANT
    new JoystickButton(manettePilote, XboxController.Button.kA.value)
        .whileTrue(new StartEndCommand(
            () -> { subsystemRamasseur.rouleauIn(); subsystemConvoyeur.avant(); },
            () -> { subsystemRamasseur.rouleauStop(); subsystemConvoyeur.stop(); },
            subsystemRamasseur, subsystemConvoyeur
        ));

    // B (hold) : ramasseur OUT + convoyeur ARRIÈRE
    new JoystickButton(manettePilote, XboxController.Button.kB.value)
        .whileTrue(new StartEndCommand(
            () -> { subsystemRamasseur.rouleauOut(); subsystemConvoyeur.arriere(); },
            () -> { subsystemRamasseur.rouleauStop(); subsystemConvoyeur.stop(); },
            subsystemRamasseur, subsystemConvoyeur
        ));

    // LB (hold) : déployer ramasseur
    new JoystickButton(manettePilote, XboxController.Button.kLeftBumper.value)
        .whileTrue(new StartEndCommand(
            () -> subsystemRamasseur.deployer(),
            () -> subsystemRamasseur.deployStop(),
            subsystemRamasseur
        ));

    // BACK (hold) : rentrer ramasseur (stop auto si limit switch)
    new JoystickButton(manettePilote, XboxController.Button.kBack.value)
        .whileTrue(new StartEndCommand(
            () -> subsystemRamasseur.rentrer(),
            () -> subsystemRamasseur.deployStop(),
            subsystemRamasseur
        ));

    // RB (hold) : shooter spin
    new JoystickButton(manettePilote, XboxController.Button.kRightBumper.value)
        .whileTrue(new StartEndCommand(
            () -> subsystemCanon.spinUp(),
            () -> subsystemCanon.spinDown(),
            subsystemCanon
        ));

    // RT (hold) : feed convoyeur (seuil 0.5)
    new Trigger(() -> manettePilote.getRightTriggerAxis() > 0.5)
        .whileTrue(new StartEndCommand(
            () -> subsystemConvoyeur.avant(),
            () -> subsystemConvoyeur.stop(),
            subsystemConvoyeur
        ));

    // Y (hold) : grimpeur monter
    new JoystickButton(manettePilote, XboxController.Button.kY.value)
        .whileTrue(new StartEndCommand(
            () -> subsystemGrimpeur.monter(),
            () -> subsystemGrimpeur.stop(),
            subsystemGrimpeur
        ));

    // X (hold) : grimpeur descendre
    new JoystickButton(manettePilote, XboxController.Button.kX.value)
        .whileTrue(new StartEndCommand(
            () -> subsystemGrimpeur.descendre(),
            () -> subsystemGrimpeur.stop(),
            subsystemGrimpeur
        ));

    // POV up/down (hold) : pivot canon manuel
    new POVButton(manettePilote, 0)   // up
        .whileTrue(new StartEndCommand(
            () -> subsystemCanon.pivotHaut(),
            () -> subsystemCanon.pivotStop(),
            subsystemCanon
        ));

    new POVButton(manettePilote, 180) // down
        .whileTrue(new StartEndCommand(
            () -> subsystemCanon.pivotBas(),
            () -> subsystemCanon.pivotStop(),
            subsystemCanon
        ));
  }

  public Command obtenirCommandeAutonome() {
    return null;
  }
}