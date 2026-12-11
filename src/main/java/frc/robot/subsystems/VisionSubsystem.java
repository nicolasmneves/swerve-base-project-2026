package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static frc.robot.constants.VisionConstants.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.VisionConstants.Camera;
import java.util.ArrayList;
import java.util.List;
import limelight.Limelight;
import limelight.networktables.AngularVelocity3d;
import limelight.networktables.LimelightPoseEstimator;
import limelight.networktables.LimelightPoseEstimator.EstimationMode;
import limelight.networktables.Orientation3d;
import limelight.networktables.PoseEstimate;
import limelight.sim.LimelightSim;
import limelight.sim.LimelightSimSettings;

/**
 * Visão com AprilTags (Limelight + MegaTag2, pela biblioteca YALL). A cada ciclo, para CADA
 * câmera:
 *
 * <ol>
 *   <li>manda a orientação do giroscópio para a Limelight (o MegaTag2 precisa);
 *   <li>lê a pose que ela calculou;
 *   <li>joga fora se for ruim (filtro);
 *   <li>entrega ao swerve com o desvio padrão (o estimador mistura com a odometria).
 * </ol>
 *
 * <p>Não comanda motor nenhum: nenhum comando precisa "usar" a visão. Ela é um SubsystemBase só
 * para ter o periodic() chamado sozinho, DEPOIS do swerve (porque é criada depois dele).
 */
public class VisionSubsystem extends SubsystemBase {

  private final SwerveSubsystem drivebase;
  private final List<CameraIO> cameras = new ArrayList<>();

  // Para o AdvantageScope: arraste para o campo 2D/3D.
  private final StructPublisher<Pose2d> estimatePublisher =
      NetworkTableInstance.getDefault().getStructTopic("Vision/Estimate", Pose2d.struct).publish();
  private final StructPublisher<Pose2d> truthPublisher =
      NetworkTableInstance.getDefault().getStructTopic("Vision/Truth", Pose2d.struct).publish();

  public VisionSubsystem(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
    for (Camera camera : Camera.values()) {
      cameras.add(new CameraIO(camera));
    }
  }

  @Override
  public void periodic() {
    var orientation =
        new Orientation3d(
            drivebase.getGyroRotation3d(),
            new AngularVelocity3d(
                DegreesPerSecond.of(0),
                DegreesPerSecond.of(0),
                RadiansPerSecond.of(drivebase.getYawRateRadPerSec())));

    for (CameraIO camera : cameras) {
      // 1) MegaTag2: a câmera precisa saber para onde o robô está virado AGORA.
      camera.limelight.getSettings().withRobotOrientation(orientation);

      // 2) A pose que a câmera calculou (azul = origem do campo, igual ao WPILib).
      var estimate = camera.poseEstimator.getPoseEstimate();
      String status = "no tags";
      if (estimate.isPresent()) {
        String rejection = rejectionReason(estimate.get());
        if (rejection == null) {
          // 4) Entrega ao swerve.
          var pose = estimate.get().pose.toPose2d();
          double xy = xyStdDev(estimate.get());
          drivebase.addVisionMeasurement(
              pose, estimate.get().timestampSeconds, VecBuilder.fill(xy, xy, THETA_STD_DEV));
          camera.posePublisher.set(pose);
          status = "OK (" + estimate.get().tagCount + " tags)";
        } else {
          status = rejection;
        }
      }
      SmartDashboard.putString("Vision/" + camera.config.name + "/Status", status);
    }

    estimatePublisher.set(drivebase.getPose());
  }

  /**
   * 3) Filtro. Devolve o MOTIVO de jogar a medida fora, ou null se ela é boa. Aqui é o lugar para
   * acrescentar filtros (ex.: pose fora do campo).
   */
  private String rejectionReason(PoseEstimate estimate) {
    if (!estimate.hasData || estimate.tagCount == 0) {
      return "no tags";
    }
    if (Math.abs(drivebase.getYawRateRadPerSec()) > MAX_YAW_RATE.in(RadiansPerSecond)) {
      return "spinning too fast";
    }
    var maxDistance = estimate.tagCount == 1 ? MAX_DISTANCE_SINGLE_TAG : MAX_DISTANCE_MULTI_TAG;
    if (estimate.avgTagDist > maxDistance.in(Meters)) {
      return "tags too far";
    }
    return null;
  }

  /** Confiança: longe = desvio maior (confia menos); mais tags = desvio menor (confia mais). */
  private double xyStdDev(PoseEstimate estimate) {
    return XY_STD_DEV_BASE * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount;
  }

  /** Alguma câmera está vendo uma AprilTag agora? */
  public boolean seesTag() {
    for (CameraIO camera : cameras) {
      var estimate = camera.poseEstimator.getPoseEstimate();
      if (estimate.isPresent() && estimate.get().tagCount > 0) {
        return true;
      }
    }
    return false;
  }

  @Override
  public void simulationPeriodic() {
    // Na simulação as Limelights "veem" o campo a partir de onde o robô está DE VERDADE.
    var truth = drivebase.getSimulationTruePose();
    if (truth.isEmpty()) {
      return;
    }
    for (CameraIO camera : cameras) {
      camera.sim.update(truth.get());
    }
    truthPublisher.set(truth.get());
    SmartDashboard.putNumber(
        "Vision/Error (m)",
        drivebase.getPose().getTranslation().getDistance(truth.get().getTranslation()));
  }

  /** Uma Limelight: a câmera, o estimador de pose e (na simulação) a câmera de mentira. */
  private static class CameraIO {
    final Camera config;
    final Limelight limelight;
    final LimelightPoseEstimator poseEstimator;
    final LimelightSim sim;
    final StructPublisher<Pose2d> posePublisher;

    CameraIO(Camera config) {
      this.config = config;
      limelight = new Limelight(config.name);
      // Diz à Limelight onde ela está no robô (fica salvo nela).
      limelight.getSettings().withCameraOffset(config.robotToCamera).save();
      poseEstimator = limelight.createPoseEstimator(EstimationMode.MEGATAG2);
      posePublisher =
          NetworkTableInstance.getDefault()
              .getStructTopic("Vision/" + config.name + "/Pose", Pose2d.struct)
              .publish();

      if (RobotBase.isSimulation()) {
        var model = config.model;
        sim =
            new LimelightSim(
                    limelight,
                    new LimelightSimSettings()
                        .withResolution(model.width, model.height)
                        .withFOV(model.horizontalFovDeg, model.verticalFovDeg))
                .withRobotToCameraTransform(
                    new Transform3d(
                        config.robotToCamera.getTranslation(), config.robotToCamera.getRotation()))
                .withAprilTagFieldLayout(AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));
      } else {
        sim = null;
      }
    }
  }
}
