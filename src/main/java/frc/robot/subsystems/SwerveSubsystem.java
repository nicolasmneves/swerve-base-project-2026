package frc.robot.subsystems;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static frc.robot.constants.Constants.DrivebaseConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.AllianceUtil;
import java.io.File;
import java.io.IOException;
import java.util.Optional;
import java.util.function.Supplier;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

/**
 * Swerve + odometria + PathPlanner. Quem monta tudo é o YAGSL, lendo os JSON de
 * src/main/deploy/swerve: lá estão os IDs dos motores, onde cada módulo fica, as reduções e os PIDs
 * dos módulos.
 *
 * <p>Para um robô novo, normalmente só os JSON (e o settings.json do PathPlanner) mudam; esta
 * classe continua igual.
 */
public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;

  public SwerveSubsystem() {
    // Telemetria ANTES de criar o SwerveDrive (evita criar objetos à toa).
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try {
      File directory = new File(Filesystem.getDeployDirectory(), "swerve");
      swerveDrive =
          new SwerveParser(directory).createSwerveDrive(MAX_SPEED.in(MetersPerSecond), STARTING_POSE);
    } catch (IOException e) {
      throw new RuntimeException("Não consegui ler os JSON de deploy/swerve", e);
    }
    swerveDrive.setHeadingCorrection(false); // só ajuda quando o robô gira pelo ângulo (heading)
    swerveDrive.setCosineCompensator(!RobotBase.isSimulation()); // na simulação atrapalha
    swerveDrive.setAngularVelocityCompensation(true, true, 0.1); // corrige o "puxar" ao girar
    swerveDrive.setModuleEncoderAutoSynchronize(false, 1);

    // A odometria passa a ser atualizada no periodic() (e não numa thread separada): assim a
    // visão sempre recebe o ângulo do MESMO ciclo e entrega a pose depois da odometria.
    swerveDrive.stopOdometryThread();

    setupPathPlanner();
  }

  /** Liga o PathPlanner neste swerve (autônomos e driveToPose). */
  private void setupPathPlanner() {
    RobotConfig config;
    try {
      // Massa, inércia, motores e posição dos módulos: vêm do app do PathPlanner (settings.json).
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      DriverStation.reportError("PathPlanner: erro lendo deploy/pathplanner/settings.json", e.getStackTrace());
      return;
    }
    AutoBuilder.configure(
        this::getPose,
        this::resetOdometry,
        this::getRobotVelocity,
        // O PathPlanner manda a velocidade + a força de cada roda (feedforward).
        (speeds, feedforwards) ->
            swerveDrive.drive(
                speeds,
                swerveDrive.kinematics.toSwerveModuleStates(speeds),
                feedforwards.linearForces()),
        new PPHolonomicDriveController(
            new PIDConstants(PATH_TRANSLATION_KP, 0, 0), new PIDConstants(PATH_ROTATION_KP, 0, 0)),
        config,
        AllianceUtil::isRed, // no vermelho os caminhos são espelhados
        this);

    // A primeira busca de caminho é lenta: "aquece" logo no começo.
    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /** O SwerveDrive do YAGSL (o SwerveInputStream precisa dele). */
  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  /** Anda com as velocidades que o fornecedor der (em relação ao CAMPO), enquanto rodar. */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(() -> swerveDrive.driveFieldOriented(velocity.get())).withName("Drive");
  }

  /** Trava as rodas em "X": fica difícil de empurrar. Fica travado enquanto o comando rodar. */
  public Command lock() {
    return run(swerveDrive::lockPose).withName("Lock");
  }

  /**
   * Faz a direção para onde o robô está virado virar a "frente" do campo para o piloto. No
   * vermelho, a frente do piloto é 180° no campo.
   */
  public Command zeroGyro() {
    return runOnce(
            () -> {
              swerveDrive.zeroGyro();
              if (AllianceUtil.isRed()) {
                resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.k180deg));
              }
            })
        .withName("Zero Gyro");
  }

  /**
   * Vai até a pose DESVIANDO dos obstáculos (pathfinding do PathPlanner) e TERMINA ao chegar. Bom
   * para ir até um lugar do campo durante o teleop.
   */
  public Command driveToPose(Pose2d pose) {
    PathConstraints constraints =
        new PathConstraints(
            swerveDrive.getMaximumChassisVelocity(),
            DRIVE_TO_POSE_MAX_ACCELERATION,
            swerveDrive.getMaximumChassisAngularVelocity(),
            Math.toRadians(720));
    return AutoBuilder.pathfindToPose(pose, constraints, MetersPerSecond.of(0))
        .withName("Drive To Pose");
  }

  /** Diz para a odometria "você está AQUI" (ex.: no começo do autônomo). */
  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  /** Onde o robô acha que está (odometria + visão). */
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  /** Velocidade em relação ao robô (o PathPlanner precisa). */
  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }

  /** Para a visão (MegaTag2): a orientação do giroscópio. */
  public Rotation3d getGyroRotation3d() {
    return swerveDrive.getGyroRotation3d();
  }

  /** Para a visão: quão rápido o robô está girando, em rad/s. */
  public double getYawRateRadPerSec() {
    return swerveDrive.getRobotVelocity().omegaRadiansPerSecond;
  }

  /**
   * A visão entrega uma pose: o estimador MISTURA com a odometria, pesando pelo desvio padrão.
   *
   * @param timestampSeconds QUANDO a foto foi tirada (o estimador "volta no tempo")
   * @param stdDevs desvio padrão em x (m), y (m) e ângulo (rad): menor = confia mais
   */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    swerveDrive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  /** SÓ NA SIMULAÇÃO: onde o robô está DE VERDADE (a física do maple-sim). */
  public Optional<Pose2d> getSimulationTruePose() {
    return swerveDrive.getSimulationDriveTrainPose();
  }

  /** true = freio (rodas seguram), false = solto (dá para empurrar o robô com a mão). */
  public void setMotorBrake(boolean brake) {
    swerveDrive.setMotorIdleMode(brake);
  }

  @Override
  public void periodic() {
    // Odometria (rodas + giroscópio). A visão roda logo depois (VisionSubsystem.periodic).
    swerveDrive.updateOdometry();
  }
}
