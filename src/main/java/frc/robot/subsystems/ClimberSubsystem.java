package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ClimberSubsystem extends SubsystemBase {

  private final SparkMax moteurGrimpeur =
      new SparkMax(Constants.Outils.ID_GRIMPEUR, MotorType.kBrushless);

  public ClimberSubsystem() {
    SparkMaxConfig cfg = new SparkMaxConfig();
    cfg.idleMode(IdleMode.kBrake);
    cfg.smartCurrentLimit(60);
    cfg.inverted(false);

    moteurGrimpeur.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public void monter() {
    moteurGrimpeur.set(+Constants.Outils.PCT_GRIMPEUR);
  }

  public void descendre() {
    moteurGrimpeur.set(-Constants.Outils.PCT_GRIMPEUR);
  }

  public void stop() {
    moteurGrimpeur.stopMotor();
  }
}