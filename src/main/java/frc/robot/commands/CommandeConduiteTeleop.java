package frc.robot.commands;

import frc.robot.Constants;
import frc.robot.subsystems.DriveSubsystem;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class CommandeConduiteTeleop extends Command {

  private final DriveSubsystem subsystemConduite;
  private final XboxController manette;
  private final boolean relatifTerrain;

  // pour ne pas spammer la console
  private int compteurPrint = 0;

  public CommandeConduiteTeleop(DriveSubsystem subsystemConduite, XboxController manette, boolean relatifTerrain) {
    this.subsystemConduite = subsystemConduite;
    this.manette = manette;
    this.relatifTerrain = relatifTerrain;
    addRequirements(subsystemConduite);
  }

  @Override
  public void execute() {
    compteurPrint++;
    if (compteurPrint >= 25) { // ~2 fois/seconde
      System.out.println("TELEOP EXECUTE RUNNING");
      compteurPrint = 0;
    }

    double axeY_Gauche = -manette.getLeftY();
    double axeX_Gauche = -manette.getLeftX();
    double axeX_Droit  = -manette.getRightX();

    axeY_Gauche = MathUtil.applyDeadband(axeY_Gauche, Constants.OI.ZONE_MORTE_TRANSLATION);
    axeX_Gauche = MathUtil.applyDeadband(axeX_Gauche, Constants.OI.ZONE_MORTE_TRANSLATION);
    axeX_Droit  = MathUtil.applyDeadband(axeX_Droit,  Constants.OI.ZONE_MORTE_ROTATION);

    SmartDashboard.putNumber("AXE LY (deadband)", axeY_Gauche);
    SmartDashboard.putNumber("AXE LX (deadband)", axeX_Gauche);
    SmartDashboard.putNumber("AXE RX (deadband)", axeX_Droit);

    double vitesseX = axeY_Gauche * Constants.Drive.VITESSE_MAX_METRES_PAR_SECONDE;
    double vitesseY = axeX_Gauche * Constants.Drive.VITESSE_MAX_METRES_PAR_SECONDE;
    double vitesseRotation = axeX_Droit * Constants.Drive.VITESSE_ROTATION_MAX_RADIANS_PAR_SECONDE;

    subsystemConduite.conduire(vitesseX, vitesseY, vitesseRotation, relatifTerrain);
  }

  @Override
  public void end(boolean interrompu) {
    subsystemConduite.arreter();
  }
}
