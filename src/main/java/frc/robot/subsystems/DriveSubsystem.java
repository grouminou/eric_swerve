package frc.robot.subsystems;

import frc.robot.Constants;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

  // ====== TEST MODE ======
  // Mets ca a true pour le test rotation fixe (isoler cinematique vs module)
  // (idealement ajoute aussi la constante dans Constants, voir plus bas)
  private static final boolean MODE_TEST_ROTATION_FIXE = false;

  private final Pigeon2 gyroscope = new Pigeon2(Constants.Drive.ID_PIGEON2);

  private final SwerveModule moduleAvantGauche = new SwerveModule(
      Constants.Drive.ID_MOTEUR_DRIVE_AVANT_GAUCHE,
      Constants.Drive.ID_MOTEUR_PIVOT_AVANT_GAUCHE,
      Constants.Drive.INVERSER_DRIVE_AVANT_GAUCHE,
      Constants.Drive.INVERSER_PIVOT_AVANT_GAUCHE,
      Constants.Drive.ANGLE_ZERO_ABSOLU_AVANT_GAUCHE,
      "AG"
  );

  private final SwerveModule moduleAvantDroit = new SwerveModule(
      Constants.Drive.ID_MOTEUR_DRIVE_AVANT_DROIT,
      Constants.Drive.ID_MOTEUR_PIVOT_AVANT_DROIT,
      Constants.Drive.INVERSER_DRIVE_AVANT_DROIT,
      Constants.Drive.INVERSER_PIVOT_AVANT_DROIT,
      Constants.Drive.ANGLE_ZERO_ABSOLU_AVANT_DROIT,
      "AD"
  );

  private final SwerveModule moduleArriereGauche = new SwerveModule(
      Constants.Drive.ID_MOTEUR_DRIVE_ARRIERE_GAUCHE,
      Constants.Drive.ID_MOTEUR_PIVOT_ARRIERE_GAUCHE,
      Constants.Drive.INVERSER_DRIVE_ARRIERE_GAUCHE,
      Constants.Drive.INVERSER_PIVOT_ARRIERE_GAUCHE,
      Constants.Drive.ANGLE_ZERO_ABSOLU_ARRIERE_GAUCHE,
      "RG"
  );

  private final SwerveModule moduleArriereDroit = new SwerveModule(
      Constants.Drive.ID_MOTEUR_DRIVE_ARRIERE_DROIT,
      Constants.Drive.ID_MOTEUR_PIVOT_ARRIERE_DROIT,
      Constants.Drive.INVERSER_DRIVE_ARRIERE_DROIT,
      Constants.Drive.INVERSER_PIVOT_ARRIERE_DROIT,
      Constants.Drive.ANGLE_ZERO_ABSOLU_ARRIERE_DROIT,
      "RD"
  );

  private final SwerveDriveKinematics cinematique = new SwerveDriveKinematics(
      Constants.Drive.POSITION_MODULE_AVANT_GAUCHE,
      Constants.Drive.POSITION_MODULE_ARRIERE_DROIT,
      Constants.Drive.POSITION_MODULE_ARRIERE_GAUCHE,
      Constants.Drive.POSITION_MODULE_AVANT_DROIT
  );

  private final SwerveDrivePoseEstimator estimateurPosition;

  public DriveSubsystem() {
    gyroscope.reset();

    estimateurPosition = new SwerveDrivePoseEstimator(
        cinematique,
        obtenirOrientation(),
        obtenirPositionsModules(),
        new Pose2d()
    );
  }

  public Rotation2d obtenirOrientation() {
    return Rotation2d.fromDegrees(gyroscope.getYaw().getValueAsDouble());
  }

  private SwerveModulePosition[] obtenirPositionsModules() {
    return new SwerveModulePosition[] {
        moduleAvantGauche.obtenirPosition(),
        moduleAvantDroit.obtenirPosition(),
        moduleArriereGauche.obtenirPosition(),
        moduleArriereDroit.obtenirPosition()
    };
  }

  @Override
  public void periodic() {
    estimateurPosition.update(obtenirOrientation(), obtenirPositionsModules());
    // Affichage des valeurs actuelles pour ajuster les valeurs zero dans le programme
    SmartDashboard.putNumber("Zero/AG_deg", moduleAvantGauche.getAngleAbsoluBrutDegres());
    SmartDashboard.putNumber("Zero/AD_deg", moduleAvantDroit.getAngleAbsoluBrutDegres());
    SmartDashboard.putNumber("Zero/RG_deg", moduleArriereGauche.getAngleAbsoluBrutDegres());
    SmartDashboard.putNumber("Zero/RD_deg", moduleArriereDroit.getAngleAbsoluBrutDegres());
  }

  public void conduire(double vitesseX, double vitesseY, double vitesseRotation, boolean relatifTerrain) {

    // Debug console (DriverStation -> Diagnostics -> Console)
    System.out.println("VX=" + vitesseX + " VY=" + vitesseY + " ROT=" + vitesseRotation);

    double magnitude = Math.hypot(vitesseX, vitesseY);

    // NEUTRE : aucune commande (zero mouvement)
    if (magnitude < 0.02 && Math.abs(vitesseRotation) < 0.02) {
      moduleAvantGauche.neutralHold();
      moduleAvantDroit.neutralHold();
      moduleArriereGauche.neutralHold();
      moduleArriereDroit.neutralHold();
      return;
    }

    // ====== MODE TEST ROTATION FIXE (diagnostic) ======
    // Si tu mets MODE_TEST_ROTATION_FIXE=true :
    //  - on ignore la cinematique (angles fixes à 0 degres)
    //  - on envoie seulement une vitesse identique aux 4 modules
    //  -> si ca devient encore fou : problème module/inversion/encodeur
    if (MODE_TEST_ROTATION_FIXE) {
      SwerveModuleState[] etatsTest = new SwerveModuleState[] {
          new SwerveModuleState(vitesseRotation, new Rotation2d()),
          new SwerveModuleState(vitesseRotation, new Rotation2d()),
          new SwerveModuleState(vitesseRotation, new Rotation2d()),
          new SwerveModuleState(vitesseRotation, new Rotation2d())
      };

      moduleAvantGauche.definirEtatCible(etatsTest[0]);
      moduleAvantDroit.definirEtatCible(etatsTest[1]);
      moduleArriereGauche.definirEtatCible(etatsTest[2]);
      moduleArriereDroit.definirEtatCible(etatsTest[3]);
      return;
    }

    // ====== MODE NORMAL ======
    ChassisSpeeds vitesses = relatifTerrain
        ? ChassisSpeeds.fromFieldRelativeSpeeds(vitesseX, vitesseY, vitesseRotation, obtenirOrientation())
        : new ChassisSpeeds(vitesseX, vitesseY, vitesseRotation);

    SwerveModuleState[] etats = cinematique.toSwerveModuleStates(vitesses);
    SwerveDriveKinematics.desaturateWheelSpeeds(etats, Constants.Drive.VITESSE_MAX_METRES_PAR_SECONDE);

    moduleAvantGauche.definirEtatCible(etats[0]);
    moduleAvantDroit.definirEtatCible(etats[1]);
    moduleArriereGauche.definirEtatCible(etats[2]);
    moduleArriereDroit.definirEtatCible(etats[3]);
  }

  public void arreter() {
    moduleAvantGauche.arreter();
    moduleAvantDroit.arreter();
    moduleArriereGauche.arreter();
    moduleArriereDroit.arreter();
  }
}
