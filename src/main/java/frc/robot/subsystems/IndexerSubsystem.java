package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IndexerSubsystem extends SubsystemBase {

  private final SparkMax moteurConvoyeur =
      new SparkMax(Constants.Outils.ID_CONVOYEUR, MotorType.kBrushless);

  public IndexerSubsystem() {
    SparkMaxConfig cfg = new SparkMaxConfig();
    cfg.idleMode(IdleMode.kBrake);
    cfg.smartCurrentLimit(40);
    cfg.inverted(false);
    moteurConvoyeur.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public void avant() {
    moteurConvoyeur.set(+Constants.Outils.PCT_CONVOYEUR);
  }

  public void arriere() {
    moteurConvoyeur.set(-Constants.Outils.PCT_CONVOYEUR);
  }

  public void stop() {
    moteurConvoyeur.stopMotor();
  }
}