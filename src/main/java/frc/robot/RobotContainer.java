package frc.robot;

import static frc.robot.constants.Constants.OperatorConstants.*;
import static frc.robot.constants.ArmConstants.INTAKE_ANGLE;
import static frc.robot.constants.ArmConstants.SCORE_ANGLE;
import static frc.robot.constants.ArmConstants.STOWED_ANGLE;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import swervelib.SwerveInputStream;

/**
 * O "dono" dos subsystems e dos botões.
 *
 * <p>PARA ADICIONAR UM SUBSYSTEM: crie o campo aqui (DEPOIS do swerve e da visão) e ligue os botões
 * no configureBindings(). O periodic() dele é chamado sozinho pelo CommandScheduler.
 */
public class RobotContainer {
  // A ORDEM importa: o periodic() roda na ordem de criação (swerve -> visão -> mecanismos).
  public final SwerveSubsystem drivebase = new SwerveSubsystem();
  public final VisionSubsystem vision = new VisionSubsystem(drivebase);
  public final ArmSubsystem arm = new ArmSubsystem();

  public final CommandXboxController driverController =
      new CommandXboxController(DRIVER_CONTROLLER_PORT);

  /** Botões normais só valem no Teleop; os do SysId só no modo Test da Driver Station. */
  private final Trigger teleop = RobotModeTriggers.teleop();

  private final Trigger test = RobotModeTriggers.test();

  private final SendableChooser<Command> autoChooser;

  public RobotContainer() {
    configureBindings();

    // Lista os autônomos de deploy/pathplanner/autos no dashboard.
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  /**
   * Analógico esquerdo anda; analógico direito gira (ou aponta, se HEADING_MODE). LB = trava em X.
   * Start = zera o gyro.
   *
   * <p>Os botões dos mecanismos usam ".and(teleop)" e os do SysId ".and(test)": assim o mesmo botão
   * pode ter uma função no Teleop e outra no modo Test, sem brigar.
   *
   * <p>Braço: direcional cima = guardado, baixo = coleta, direita = pontuar.
   */
  private void configureBindings() {
    // Analógicos -> velocidades (deadband, escala e lado da aliança já tratados).
    SwerveInputStream driveInput =
        SwerveInputStream.of(
                drivebase.getSwerveDrive(),
                () -> -driverController.getLeftY(),
                () -> -driverController.getLeftX())
            .withControllerRotationAxis(() -> -driverController.getRightX())
            .deadband(DEADBAND)
            .scaleTranslation(TRANSLATION_SCALE)
            .scaleRotation(ROTATION_SCALE)
            .allianceRelativeControl(true);

    if (HEADING_MODE) {
      driveInput =
          driveInput
              .copy()
              .withControllerHeadingAxis(driverController::getRightX, driverController::getRightY)
              .headingWhile(true);
    }

    drivebase.setDefaultCommand(drivebase.driveFieldOriented(driveInput));

    driverController.leftBumper().and(teleop).whileTrue(drivebase.lock());
    driverController.start().onTrue(drivebase.zeroGyro());

    // ---- Subsystems: ligue os botões deles aqui (".and(teleop)") ----
    // Braço: direcional cima = guardado, baixo = coleta, direita = pontuar
    driverController.povUp().and(teleop).onTrue(arm.holdAngle(STOWED_ANGLE));
    driverController.povDown().and(teleop).onTrue(arm.holdAngle(INTAKE_ANGLE));
    driverController.povRight().and(teleop).onTrue(arm.holdAngle(SCORE_ANGLE));

    // ---- SysId: só no modo Test (".and(test)") ----
    // SysId do braço (modo Test), no DIRECIONAL. SEGURE cada botão até o teste parar sozinho:
    // cima = quase-estático subindo, direita = dinâmico subindo (antes, segure RB para levar à
    // COLETA); baixo = quase-estático descendo, esquerda = dinâmico descendo (comece GUARDADO).
    driverController.rightBumper().and(test).whileTrue(arm.holdAngle(INTAKE_ANGLE));
    driverController.povUp().and(test).whileTrue(arm.sysIdQuasistatic(Direction.kForward));
    driverController.povRight().and(test).whileTrue(arm.sysIdDynamic(Direction.kForward));
    driverController.povDown().and(test).whileTrue(arm.sysIdQuasistatic(Direction.kReverse));
    driverController.povLeft().and(test).whileTrue(arm.sysIdDynamic(Direction.kReverse));
  }

  /** O autônomo escolhido no dashboard. */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  /** true = freio nos motores do swerve. */
  public void setMotorBrake(boolean brake) {
    drivebase.setMotorBrake(brake);
  }
}
