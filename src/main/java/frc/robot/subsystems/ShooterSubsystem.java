package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

  private final SparkMax moteurTireurPrincipal =
      new SparkMax(Constants.Outils.ID_TIREUR_PRINCIPAL, MotorType.kBrushless);

  private final SparkMax moteurTireurSecondaire =
      Constants.Outils.UTILISER_TIREUR_SECONDAIRE
          ? new SparkMax(Constants.Outils.ID_TIREUR_SECONDAIRE, MotorType.kBrushless)
          : null;

  private final SparkMax moteurTireurAux =
      Constants.Outils.UTILISER_TIREUR_AUX
          ? new SparkMax(Constants.Outils.ID_TIREUR_AUX, MotorType.kBrushless)
          : null;

  private final SparkMax moteurPivotCanon =
      new SparkMax(Constants.Outils.ID_PIVOT_CANON, MotorType.kBrushless);

  public ShooterSubsystem() {

    // Flywheel(s) : vitesse -> Coast
    SparkMaxConfig cfgFly = new SparkMaxConfig();
    cfgFly.idleMode(IdleMode.kCoast);
    cfgFly.smartCurrentLimit(60);
    cfgFly.inverted(false);
    moteurTireurPrincipal.configure(cfgFly, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    if (moteurTireurSecondaire != null) {
      moteurTireurSecondaire.configure(cfgFly, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
    if (moteurTireurAux != null) {
      moteurTireurAux.configure(cfgFly, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // Pivot : torque -> Brake
    SparkMaxConfig cfgPivot = new SparkMaxConfig();
    cfgPivot.idleMode(IdleMode.kBrake);
    cfgPivot.smartCurrentLimit(30);
    cfgPivot.inverted(false);
    moteurPivotCanon.configure(cfgPivot, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public void spinUp() {
    moteurTireurPrincipal.set(+Constants.Outils.PCT_TIREUR);
    if (moteurTireurSecondaire != null) moteurTireurSecondaire.set(+Constants.Outils.PCT_TIREUR);
    if (moteurTireurAux != null) moteurTireurAux.set(+Constants.Outils.PCT_TIREUR);
  }

  public void spinDown() {
    moteurTireurPrincipal.stopMotor();
    if (moteurTireurSecondaire != null) moteurTireurSecondaire.stopMotor();
    if (moteurTireurAux != null) moteurTireurAux.stopMotor();
  }

  public void pivotHaut() {
    moteurPivotCanon.set(+Constants.Outils.PCT_PIVOT);
  }

  public void pivotBas() {
    moteurPivotCanon.set(-Constants.Outils.PCT_PIVOT);
  }

  public void pivotStop() {
    moteurPivotCanon.stopMotor();
  }
}