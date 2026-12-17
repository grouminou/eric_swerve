package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static final class OI {
    public static final int PORT_MANETTE_PILOTE = 0;
    public static final double ZONE_MORTE_TRANSLATION = 0.08;
    public static final double ZONE_MORTE_ROTATION = 0.10;
  }
//
  public static final class Drive {

    // CAN IDs
    public static final int ID_MOTEUR_DRIVE_AVANT_GAUCHE = 4;
    public static final int ID_MOTEUR_DRIVE_AVANT_DROIT = 3;
    public static final int ID_MOTEUR_DRIVE_ARRIERE_GAUCHE = 1;
    public static final int ID_MOTEUR_DRIVE_ARRIERE_DROIT = 2;

    public static final int ID_MOTEUR_PIVOT_AVANT_GAUCHE = 8;
    public static final int ID_MOTEUR_PIVOT_AVANT_DROIT = 7;
    public static final int ID_MOTEUR_PIVOT_ARRIERE_GAUCHE = 5;
    public static final int ID_MOTEUR_PIVOT_ARRIERE_DROIT = 6;

    public static final int ID_PIGEON2 = 10;

    // Dimensions
    public static final double LARGEUR_CHASSIS = Units.inchesToMeters(23.625);
    public static final double EMPATTEMENT = Units.inchesToMeters(23.625);

    // Positions modules
    public static final Translation2d POSITION_MODULE_AVANT_GAUCHE =
        new Translation2d(EMPATTEMENT / 2.0, LARGEUR_CHASSIS / 2.0);

    public static final Translation2d POSITION_MODULE_AVANT_DROIT =
        new Translation2d(EMPATTEMENT / 2.0, -LARGEUR_CHASSIS / 2.0);

    public static final Translation2d POSITION_MODULE_ARRIERE_GAUCHE =
        new Translation2d(-EMPATTEMENT / 2.0, LARGEUR_CHASSIS / 2.0);

    public static final Translation2d POSITION_MODULE_ARRIERE_DROIT =
        new Translation2d(-EMPATTEMENT / 2.0, -LARGEUR_CHASSIS / 2.0);

    // Vitesse max (mode test)
    public static final double VITESSE_MAX_METRES_PAR_SECONDE = 0.8;
    public static final double VITESSE_ROTATION_MAX_RADIANS_PAR_SECONDE = 1.2;

    // Roues
    public static final double DIAMETRE_ROUE_METRES = Units.inchesToMeters(4.0);
    public static final double RATIO_REDUCTION_DRIVE = 6.75;

    public static final double FACTEUR_POSITION_METRES_PAR_TOUR =
        (Math.PI * DIAMETRE_ROUE_METRES) / RATIO_REDUCTION_DRIVE;

    public static final double FACTEUR_VITESSE_MPS_PAR_RPM =
        FACTEUR_POSITION_METRES_PAR_TOUR / 60.0;

    // Offsets (actuels)
    public static final double ANGLE_ZERO_ABSOLU_AVANT_GAUCHE   = Math.toRadians(242.70);
    public static final double ANGLE_ZERO_ABSOLU_AVANT_DROIT    = Math.toRadians(240.22);
    public static final double ANGLE_ZERO_ABSOLU_ARRIERE_GAUCHE = Math.toRadians(302.06);
    public static final double ANGLE_ZERO_ABSOLU_ARRIERE_DROIT  = Math.toRadians(339.97);

    // Inversions
    public static final boolean INVERSER_DRIVE_AVANT_GAUCHE = false;
    public static final boolean INVERSER_DRIVE_AVANT_DROIT = true;
    public static final boolean INVERSER_DRIVE_ARRIERE_GAUCHE = false;
    public static final boolean INVERSER_DRIVE_ARRIERE_DROIT = true;

    public static final boolean INVERSER_PIVOT_AVANT_GAUCHE = false;
    public static final boolean INVERSER_PIVOT_AVANT_DROIT = false;
    public static final boolean INVERSER_PIVOT_ARRIERE_GAUCHE = false;
    public static final boolean INVERSER_PIVOT_ARRIERE_DROIT = false;

    // PID pivot
    public static final double PID_PIVOT_KP = 0.35;
    public static final double PID_PIVOT_KI = 0.0;
    public static final double PID_PIVOT_KD = 0.0;

    // ========= Atelier / Debug =========
    // Pour "robot roule aujourd’hui" : désactive optimize si ça te nuit.
    public static final boolean ACTIVER_OPTIMIZE = false;

    // Limite de sortie pivot (au lieu de clamp hard-coded 0.4)
    public static final double PIVOT_SORTIE_MAX = 0.8;
  }

  public static final class Outils {

    // ========= CAN IDs =========
    public static final int ID_GRIMPEUR = 9;

    public static final int ID_RAMASSEUR_ROULEAU = 11;
    public static final int ID_RAMASSEUR_DEPLOIEMENT = 12;

    public static final int ID_CONVOYEUR = 13;

    public static final int ID_TIREUR_PRINCIPAL = 14;
    public static final int ID_TIREUR_SECONDAIRE = 15; // optionnel
    public static final int ID_TIREUR_AUX = 16;        // optionnel
    public static final int ID_PIVOT_CANON = 17;

    // ========= Optionnels =========
    // IMPORTANT: mets false si non branché (sinon erreurs CAN).
    public static final boolean UTILISER_TIREUR_SECONDAIRE = false;
    public static final boolean UTILISER_TIREUR_AUX = false;

    // ========= DIO =========
    public static final int DIO_LIMIT_RAMASSEUR_RETRACT = 0;

    // ========= Vitesses atelier =========
    public static final double PCT_GRIMPEUR = 0.6;

    public static final double PCT_ROULEAU_RAMASSEUR = 0.6;
    public static final double PCT_DEPLOIEMENT = 0.35;

    public static final double PCT_CONVOYEUR = 0.6;

    public static final double PCT_TIREUR = 0.75;
    public static final double PCT_PIVOT = 0.25;
  }

  private Constants() {}
}