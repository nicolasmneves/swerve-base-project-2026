package frc.robot.constants;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;

/**
 * Visão com AprilTags (MegaTag2). Duas Limelights: uma 3G na FRENTE e uma 3A ATRÁS.
 *
 * <p>MEÇA NO ROBÔ E TROQUE OS VALORES: a posição de cada câmera é medida a partir do CENTRO do
 * robô, no chão. +x = para frente, +y = para a esquerda, +z = para cima. Pitch NEGATIVO = câmera
 * inclinada para CIMA. Yaw 180° = olhando para trás. Um erro aqui vira erro em TODA pose.
 */
public final class VisionConstants {
  private VisionConstants() {}

  /** Um lugar para cada câmera. O nome tem que ser IGUAL ao configurado na página da Limelight. */
  public enum Camera {
    FRONT(
        "limelight-front",
        new Pose3d(
            Inches.of(12), Inches.of(0), Inches.of(10),
            new Rotation3d(Degrees.of(0), Degrees.of(-20), Degrees.of(0))),
        CameraModel.LIMELIGHT_3G),
    BACK(
        "limelight-back",
        new Pose3d(
            Inches.of(-12), Inches.of(0), Inches.of(10),
            new Rotation3d(Degrees.of(0), Degrees.of(-20), Degrees.of(180))),
        CameraModel.LIMELIGHT_3A);

    public final String name;
    /** Onde a câmera fica no robô (do centro do robô para a câmera). */
    public final Pose3d robotToCamera;
    /** Só usado na simulação: a resolução e o campo de visão da câmera. */
    public final CameraModel model;

    Camera(String name, Pose3d robotToCamera, CameraModel model) {
      this.name = name;
      this.robotToCamera = robotToCamera;
      this.model = model;
    }
  }

  /** Resolução e campo de visão de cada modelo (para a simulação "enxergar" igual à câmera). */
  public enum CameraModel {
    LIMELIGHT_3G(1280, 800, 86, 54),
    LIMELIGHT_3A(640, 480, 80, 56),
    LIMELIGHT_4(1280, 800, 82, 53);

    public final double width;
    public final double height;
    public final double horizontalFovDeg;
    public final double verticalFovDeg;

    CameraModel(double width, double height, double horizontalFovDeg, double verticalFovDeg) {
      this.width = width;
      this.height = height;
      this.horizontalFovDeg = horizontalFovDeg;
      this.verticalFovDeg = verticalFovDeg;
    }
  }

  // ---- Filtro: medidas que vão para o LIXO ----
  /** Com UMA tag só, a medida fica ruim de longe. */
  public static final Distance MAX_DISTANCE_SINGLE_TAG = Meters.of(4);
  /** Com VÁRIAS tags, dá para confiar de mais longe. */
  public static final Distance MAX_DISTANCE_MULTI_TAG = Meters.of(6);
  /** Girando mais rápido que isto, a imagem borra e a latência pesa: ignora. */
  public static final AngularVelocity MAX_YAW_RATE = DegreesPerSecond.of(360);

  // ---- Confiança (desvio padrão): quanto MENOR, mais a medida puxa a pose ----
  /**
   * Desvio padrão em x e y (metros) de UMA tag a 1 m. Cresce com a distância ao quadrado e cai com
   * o número de tags: desvio = BASE * distância² / nº de tags.
   */
  public static final double XY_STD_DEV_BASE = 0.1;
  /** MegaTag2: o ângulo vem do giroscópio, que é melhor. Número gigante = não corrige o ângulo. */
  public static final double THETA_STD_DEV = 9999999;
}
