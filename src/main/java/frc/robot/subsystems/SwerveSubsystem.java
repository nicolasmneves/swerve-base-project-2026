package frc.robot.subsystems;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static frc.robot.constants.Constants.DrivebaseConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.util.AllianceUtil;
import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

/** Swerve (YAGSL) + odometria + PathPlanner. A configuração fica nos JSON de deploy/swerve. */
public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;

  public SwerveSubsystem() {
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH; // antes de criar o SwerveDrive
    try {
      File directory = new File(Filesystem.getDeployDirectory(), "swerve");
      swerveDrive =
          new SwerveParser(directory).createSwerveDrive(MAX_SPEED.in(MetersPerSecond), STARTING_POSE);
    } catch (IOException e) {
      throw new RuntimeException("Não consegui ler os JSON de deploy/swerve", e);
    }
    swerveDrive.setHeadingCorrection(false); // só para controle por ângulo
    swerveDrive.setCosineCompensator(!RobotBase.isSimulation()); // atrapalha na simulação
    swerveDrive.setAngularVelocityCompensation(true, true, 0.1); // corrige o "puxar" ao girar
    swerveDrive.setModuleEncoderAutoSynchronize(false, 1);
    // swerveDrive.pushOffsetsToEncoders(); // usa o encoder absoluto como principal

    // Odometria no periodic() (não numa thread): a visão usa o ângulo do mesmo ciclo.
    swerveDrive.stopOdometryThread();

    setupPathPlanner();
  }

  @Override
  public void periodic() {
    swerveDrive.updateOdometry(); // a visão roda logo depois (VisionSubsystem)
  }

  // ---------------------------------------------------------------- PathPlanner

  /** Liga o PathPlanner (autônomos e driveToPose). */
  private void setupPathPlanner() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings(); // deploy/pathplanner/settings.json
    } catch (Exception e) {
      DriverStation.reportError("PathPlanner: erro lendo settings.json: " + e, e.getStackTrace());
      return;
    }
    final boolean enableFeedforward = true;
    AutoBuilder.configure(
        this::getPose,
        this::resetOdometry,
        this::getRobotVelocity, // relativo ao robô
        (speeds, feedforwards) -> {
          if (enableFeedforward) {
            swerveDrive.drive(
                speeds,
                swerveDrive.kinematics.toSwerveModuleStates(speeds),
                feedforwards.linearForces());
          } else {
            swerveDrive.setChassisSpeeds(speeds);
          }
        },
        new PPHolonomicDriveController(
            new PIDConstants(PATH_TRANSLATION_KP, 0, 0), new PIDConstants(PATH_ROTATION_KP, 0, 0)),
        config,
        AllianceUtil::isRed, // no vermelho o caminho é espelhado
        this);

    // A primeira busca de caminho é lenta: "aquece" no começo.
    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /** Roda um auto do PathPlanner pelo nome. */
  public Command getAutonomousCommand(String autoName) {
    return new PathPlannerAuto(autoName);
  }

  /** Vai até a pose desviando de obstáculos (pathfinding). */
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

  /** Dirige com o setpoint generator do 254 (acelera sem patinar). Velocidades do campo. */
  public Command driveWithSetpointGeneratorFieldRelative(Supplier<ChassisSpeeds> fieldRelativeSpeeds) {
    try {
      return driveWithSetpointGenerator(
          () -> ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds.get(), getHeading()));
    } catch (Exception e) {
      DriverStation.reportError(e.toString(), true);
      return Commands.none();
    }
  }

  private Command driveWithSetpointGenerator(Supplier<ChassisSpeeds> robotRelativeSpeeds)
      throws Exception {
    SwerveSetpointGenerator generator =
        new SwerveSetpointGenerator(
            RobotConfig.fromGUISettings(), swerveDrive.getMaximumChassisAngularVelocity());
    AtomicReference<SwerveSetpoint> prevSetpoint =
        new AtomicReference<>(
            new SwerveSetpoint(
                swerveDrive.getRobotVelocity(),
                swerveDrive.getStates(),
                DriveFeedforwards.zeros(swerveDrive.getModules().length)));
    AtomicReference<Double> previousTime = new AtomicReference<>();

    return startRun(
        () -> previousTime.set(Timer.getFPGATimestamp()),
        () -> {
          double now = Timer.getFPGATimestamp();
          SwerveSetpoint setpoint =
              generator.generateSetpoint(
                  prevSetpoint.get(), robotRelativeSpeeds.get(), now - previousTime.get());
          swerveDrive.drive(
              setpoint.robotRelativeSpeeds(),
              setpoint.moduleStates(),
              setpoint.feedforwards().linearForces());
          prevSetpoint.set(setpoint);
          previousTime.set(now);
        });
  }

  // ---------------------------------------------------------------- Testes / ajuste

  /** SysId dos motores de tração (mede kS, kV, kA). */
  public Command sysIdDriveMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(new Config(), this, swerveDrive, 12, true),
        3.0, 5.0, 3.0);
  }

  /** SysId dos motores de direção. */
  public Command sysIdAngleMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(new Config(), this, swerveDrive), 3.0, 5.0, 3.0);
  }

  /** Coloca o feedforward medido no SysId. */
  public void replaceSwerveModuleFeedforward(double kS, double kV, double kA) {
    swerveDrive.replaceSwerveModuleFeedforward(new SimpleMotorFeedforward(kS, kV, kA));
  }

  /** Alinha todas as rodas para frente (conferir offsets). */
  public Command centerModulesCommand() {
    return run(() -> Arrays.asList(swerveDrive.getModules()).forEach(m -> m.setAngle(0.0)));
  }

  /** Anda para frente (relativo ao robô) até percorrer a distância, medida de onde começou. */
  public Command driveToDistanceCommand(double distanceMeters, double speedMetersPerSecond) {
    AtomicReference<Translation2d> start = new AtomicReference<>();
    return startRun(
            () -> start.set(getPose().getTranslation()),
            () -> drive(new ChassisSpeeds(speedMetersPerSecond, 0, 0)))
        .until(() -> getPose().getTranslation().getDistance(start.get()) > distanceMeters)
        .finallyDo(() -> drive(new ChassisSpeeds()));
  }

  // ---------------------------------------------------------------- Dirigir

  /** Joystick: x, y e velocidade de giro (giro ao cubo = mais suave). */
  public Command driveCommand(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX) {
    return run(
        () ->
            swerveDrive.drive(
                SwerveMath.scaleTranslation(
                    new Translation2d(
                        translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
                        translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
                    0.8),
                Math.pow(angularRotationX.getAsDouble(), 3)
                    * swerveDrive.getMaximumChassisAngularVelocity(),
                true,
                false));
  }

  /** Joystick: x, y e o segundo analógico aponta para onde o robô vira. */
  public Command driveCommand(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier headingX,
      DoubleSupplier headingY) {
    return run(
        () -> {
          Translation2d scaled =
              SwerveMath.scaleTranslation(
                  new Translation2d(translationX.getAsDouble(), translationY.getAsDouble()), 0.8);
          driveFieldOriented(
              swerveDrive.swerveController.getTargetSpeeds(
                  scaled.getX(),
                  scaled.getY(),
                  headingX.getAsDouble(),
                  headingY.getAsDouble(),
                  swerveDrive.getOdometryHeading().getRadians(),
                  swerveDrive.getMaximumChassisVelocity()));
        });
  }

  /** Comando padrão do teleop (recebe as velocidades do SwerveInputStream). */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(() -> swerveDrive.driveFieldOriented(velocity.get())).withName("Drive");
  }

  /** Velocidade em relação ao campo. */
  public void driveFieldOriented(ChassisSpeeds velocity) {
    swerveDrive.driveFieldOriented(velocity);
  }

  /** Velocidade em relação ao robô. */
  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  /** translation em m/s, rotation em rad/s (anti-horário +). */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
    swerveDrive.drive(translation, rotation, fieldRelative, false);
  }

  /** Velocidade em malha fechada. */
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  /** Joystick de 2 analógicos: um move, o outro dá o ângulo. */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY) {
    Translation2d scaled = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(
        scaled.getX(), scaled.getY(), headingX, headingY,
        getHeading().getRadians(), MAX_SPEED.in(MetersPerSecond));
  }

  /** Joystick + um ângulo alvo. */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle) {
    Translation2d scaled = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(
        scaled.getX(), scaled.getY(), angle.getRadians(),
        getHeading().getRadians(), MAX_SPEED.in(MetersPerSecond));
  }

  /** Trava as rodas em "X" enquanto o comando roda. */
  public Command lock() {
    return run(swerveDrive::lockPose).withName("Lock");
  }

  // ---------------------------------------------------------------- Giroscópio / pose

  /** Comando: a frente do robô vira a "frente" do piloto (considera a aliança). */
  public Command zeroGyro() {
    return runOnce(this::zeroGyroWithAlliance).withName("Zero Gyro");
  }

  /** Zera o gyro; no vermelho a frente do piloto é 180° no campo. */
  public void zeroGyroWithAlliance() {
    swerveDrive.zeroGyro();
    if (AllianceUtil.isRed()) {
      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.k180deg));
    }
  }

  /** Diz à odometria "você está AQUI". */
  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  /** Pose estimada (odometria + visão). */
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  /** Ângulo do robô no campo (da pose estimada, não o gyro cru). */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /** Inclinação do robô (pitch do gyro). */
  public Rotation2d getPitch() {
    return swerveDrive.getPitch();
  }

  /** Velocidade em relação ao robô (o PathPlanner precisa). */
  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }

  /** Velocidade em relação ao campo. */
  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldVelocity();
  }

  /** Desenha uma trajetória no Field2d. */
  public void postTrajectory(Trajectory trajectory) {
    swerveDrive.postTrajectory(trajectory);
  }

  /** true = freio, false = solto. */
  public void setMotorBrake(boolean brake) {
    swerveDrive.setMotorIdleMode(brake);
  }

  // ---------------------------------------------------------------- Visão

  /** Orientação do gyro (MegaTag2). */
  public Rotation3d getGyroRotation3d() {
    return swerveDrive.getGyroRotation3d();
  }

  /** Velocidade de giro em rad/s. */
  public double getYawRateRadPerSec() {
    return swerveDrive.getRobotVelocity().omegaRadiansPerSecond;
  }

  /** Mistura a pose da câmera com a odometria. stdDevs menor = confia mais. */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    swerveDrive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  /** Só na simulação: a pose real (física do maple-sim). */
  public Optional<Pose2d> getSimulationTruePose() {
    return swerveDrive.getSimulationDriveTrainPose();
  }

  // ---------------------------------------------------------------- Getters

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  public SwerveDriveKinematics getKinematics() {
    return swerveDrive.kinematics;
  }

  public SwerveController getSwerveController() {
    return swerveDrive.swerveController;
  }

  public SwerveDriveConfiguration getSwerveDriveConfiguration() {
    return swerveDrive.swerveDriveConfiguration;
  }
}
