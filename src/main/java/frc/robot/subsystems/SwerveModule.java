package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkFlex;

import com.revrobotics.spark.SparkMax;
//import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
//import com.revrobotics.spark.SparkBase.ResetMode;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveModule {

  private final SparkFlex moteurPropulsion;
  private final SparkMax moteurPivot;

  private final RelativeEncoder encodeurPropulsion;
  private final SparkAbsoluteEncoder encodeurAbsoluPivot;

  private final PIDController pidPivot;
  private final double angleZeroAbsolu;

  private Rotation2d dernierAngleCible = new Rotation2d();

  public SwerveModule(
      int idDrive,
      int idPivot,
      boolean inverserDrive,
      boolean inverserPivot,
      double offset,
      String nom
  ) {

    this.angleZeroAbsolu = offset;

    moteurPropulsion = new SparkFlex(idDrive, MotorType.kBrushless);
    moteurPivot = new SparkMax(idPivot, MotorType.kBrushless);

    // ----- CONFIG DRIVE -----
    SparkFlexConfig configDrive = new SparkFlexConfig();
    configDrive.inverted(inverserDrive);
    configDrive.idleMode(IdleMode.kBrake);
    configDrive.smartCurrentLimit(40);
    moteurPropulsion.configure(
        configDrive,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters
    );

    // ----- CONFIG PIVOT -----
    SparkMaxConfig configPivot = new SparkMaxConfig();
    configPivot.inverted(inverserPivot);
    configPivot.idleMode(IdleMode.kBrake);
    configPivot.smartCurrentLimit(30);

    AbsoluteEncoderConfig absConfig = configPivot.absoluteEncoder;
    absConfig
        .inverted(false)
        .positionConversionFactor(1.0)
        .velocityConversionFactor(1.0);

    moteurPivot.configure(
        configPivot,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters
    );

    encodeurPropulsion = moteurPropulsion.getEncoder();
    encodeurAbsoluPivot = moteurPivot.getAbsoluteEncoder();

    encodeurPropulsion.setPosition(0.0);

    pidPivot = new PIDController(
        Constants.Drive.PID_PIVOT_KP,
        Constants.Drive.PID_PIVOT_KI,
        Constants.Drive.PID_PIVOT_KD
    );

    pidPivot.enableContinuousInput(-Math.PI, Math.PI);
  }

  // ================= MESURES =================

  public double getAngleAbsoluBrutDegres() {
    return encodeurAbsoluPivot.getPosition() * 360.0;
  }

  public Rotation2d obtenirAnglePivot() {
    double rotations = encodeurAbsoluPivot.getPosition(); // 0..1 rotations
    double radians = rotations * 2.0 * Math.PI;
    radians -= angleZeroAbsolu;
    radians = MathUtil.angleModulus(radians);
    return new Rotation2d(radians);
  }

  public SwerveModulePosition obtenirPosition() {
    return new SwerveModulePosition(
        encodeurPropulsion.getPosition() * Constants.Drive.FACTEUR_POSITION_METRES_PAR_TOUR,
        obtenirAnglePivot()
    );
  }

  // ================= COMMANDES =================

  public void definirEtatCible(SwerveModuleState etatCible) {

    Rotation2d angleActuel = obtenirAnglePivot();

    // Optimize activable/désactivable via Constants pour debug atelier
    SwerveModuleState etatUtilise = Constants.Drive.ACTIVER_OPTIMIZE
        ? SwerveModuleState.optimize(etatCible, angleActuel)
        : etatCible;

    // Drive
    double commandeDrive =
        etatUtilise.speedMetersPerSecond /
        Constants.Drive.VITESSE_MAX_METRES_PAR_SECONDE;

    commandeDrive = MathUtil.clamp(commandeDrive, -1.0, 1.0);
    moteurPropulsion.set(commandeDrive);

    // Pivot PID
    dernierAngleCible = etatUtilise.angle;

    double commandePivot =
        pidPivot.calculate(
            angleActuel.getRadians(),
            etatUtilise.angle.getRadians()
        );

    commandePivot = MathUtil.clamp(
        commandePivot,
        -Constants.Drive.PIVOT_SORTIE_MAX,
        Constants.Drive.PIVOT_SORTIE_MAX
    );

    moteurPivot.set(commandePivot);
  }

  public void neutralHold() {
    // Pour l’atelier: neutralHold = STOP (évite un PID vide).
    moteurPropulsion.set(0.0);
    moteurPivot.set(0.0);
  }

  public void arreter() {
    moteurPropulsion.stopMotor();
    moteurPivot.stopMotor();
  }
}