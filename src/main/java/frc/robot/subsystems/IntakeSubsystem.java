package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {

  private final SparkMax moteurRouleau =
      new SparkMax(Constants.Outils.ID_RAMASSEUR_ROULEAU, MotorType.kBrushless);

  private final SparkMax moteurDeploiement =
      new SparkMax(Constants.Outils.ID_RAMASSEUR_DEPLOIEMENT, MotorType.kBrushless);

  private final DigitalInput limitRetract =
      new DigitalInput(Constants.Outils.DIO_LIMIT_RAMASSEUR_RETRACT);

  public IntakeSubsystem() {

    SparkMaxConfig cfgRouleau = new SparkMaxConfig();
    cfgRouleau.idleMode(IdleMode.kBrake);
    cfgRouleau.smartCurrentLimit(40);
    cfgRouleau.inverted(false);
    moteurRouleau.configure(cfgRouleau, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig cfgDeploy = new SparkMaxConfig();
    cfgDeploy.idleMode(IdleMode.kBrake);
    cfgDeploy.smartCurrentLimit(30);
    cfgDeploy.inverted(false);
    moteurDeploiement.configure(cfgDeploy, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  // NOTE: souvent câblé NC -> get() == false quand appuyé
  public boolean estEnButeeRentree() {
    return !limitRetract.get();
  }

  // Rouleau
  public void rouleauIn() {
    moteurRouleau.set(+Constants.Outils.PCT_ROULEAU_RAMASSEUR);
  }

  public void rouleauOut() {
    moteurRouleau.set(-Constants.Outils.PCT_ROULEAU_RAMASSEUR);
  }

  public void rouleauStop() {
    moteurRouleau.stopMotor();
  }

  // Déploiement
  public void deployer() {
    moteurDeploiement.set(+Constants.Outils.PCT_DEPLOIEMENT);
  }

  public void rentrer() {
    if (estEnButeeRentree()) {
      moteurDeploiement.set(0.0);
      return;
    }
    moteurDeploiement.set(-Constants.Outils.PCT_DEPLOIEMENT);
  }

  public void deployStop() {
    moteurDeploiement.stopMotor();
  }
}