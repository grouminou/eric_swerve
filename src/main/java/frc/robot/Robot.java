package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {

  private RobotContainer conteneurRobot;  // ✅ Renommé (optionnel)
  private Command commandeAutonome;        // ✅ Renommé (optionnel)

  @Override
  public void robotInit() {
    conteneurRobot = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    commandeAutonome = conteneurRobot.obtenirCommandeAutonome();  // ✅ Nouveau nom méthode
    if (commandeAutonome != null) {
      commandeAutonome.schedule();
    }
  }

  @Override
  public void teleopInit() {
    if (commandeAutonome != null) {
      commandeAutonome.cancel();
      commandeAutonome = null;
    }
  }
}