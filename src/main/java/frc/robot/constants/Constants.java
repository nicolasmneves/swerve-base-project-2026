package frc.robot.constants;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

/**
 * Constantes do robô. Usamos a biblioteca de UNIDADES (Meters.of(1.2)) em vez de double solto: o
 * compilador não deixa passar polegadas onde se esperava metros.
 *
 * <p>Os IDs, reduções e PIDs dos MÓDULOS do swerve NÃO ficam aqui: ficam nos JSON de
 * src/main/deploy/swerve (padrão do YAGSL). A visão tem o próprio arquivo (VisionConstants) e cada
 * mecanismo também (ElevatorConstants, ArmConstants, ...).
 */
public final class Constants {
  private Constants() {}

  public static final class OperatorConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;

    public static final double DEADBAND = 0.05;
    public static final double TRANSLATION_SCALE = 0.8; // 1.0 = velocidade máxima
    public static final double ROTATION_SCALE = 0.8;

    /**
     * false = analógico direito X GIRA o robô (velocidade angular). true = o analógico direito
     * APONTA para onde a frente do robô deve olhar (modo direção / heading).
     */
    public static final boolean HEADING_MODE = true;
  }

  public static final class DrivebaseConstants {
    /** Velocidade máxima do robô (Kraken X60 com redução 5.36 e roda de 4"). */
    public static final LinearVelocity MAX_SPEED = MetersPerSecond.of(4.5); // MK4i L2: ~4,7 m/s livre (Kraken) a ~5,0 (Falcon)

    /** Onde o robô começa (na simulação e antes do autônomo resetar a pose). */
    public static final Pose2d STARTING_POSE = new Pose2d(3, 3, Rotation2d.kZero);


    // ---- PathPlanner: correção do erro em cima do caminho planejado ----
    public static final double PATH_TRANSLATION_KP = 5.0;
    public static final double PATH_ROTATION_KP = 5.0;

    // ---- driveToPose(pose): o PathPlanner desvia dos obstáculos até a pose ----
    public static final double DRIVE_TO_POSE_MAX_ACCELERATION = 3.0; // m/s²
    public static final Distance POSITION_TOLERANCE = Centimeters.of(5);
    public static final Angle ANGLE_TOLERANCE = Degrees.of(5);
  }
}
