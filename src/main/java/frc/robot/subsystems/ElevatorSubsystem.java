package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.constants.ElevatorConstants.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.YamsSysId;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ElevatorConfig;
import yams.mechanisms.positional.Elevator;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

/**
 * Elevador com YAMS: PID + perfil exponencial + feedforward + soft limits + simulação física, tudo a
 * partir de UMA configuração. Os valores ficam em ElevatorConstants.
 *
 * <p>Trocar de motor: troque o SparkWrapper/SparkMax por TalonFXWrapper/TalonFX (Kraken) e o
 * DCMotor.getNEO por DCMotor.getKrakenX60. O resto continua igual.
 */
public class ElevatorSubsystem extends SubsystemBase {

  private final SmartMotorController motor =
      new SparkWrapper(
          new SparkMax(MOTOR_ID, MotorType.kBrushless),
          DCMotor.getNEO(MOTOR_COUNT),
          new SmartMotorControllerConfig(this)
              .withControlMode(ControlMode.CLOSED_LOOP)
              .withGearing(new MechanismGearing(GearBox.fromReductionStages(GEAR_RATIO)))
              .withMechanismCircumference(DRUM_CIRCUMFERENCE)
              .withClosedLoopController(KP, 0, KD)
              .withExponentialProfile(PROFILE_VOLTAGE, DCMotor.getNEO(MOTOR_COUNT), CARRIAGE_MASS, DRUM_RADIUS)
              .withFeedforward(new ElevatorFeedforward(KS, KG, KV, KA))
              .withSoftLimits(MIN_HEIGHT, MAX_HEIGHT)
              .withStartingPosition(LOW_HEIGHT)
              .withIdleMode(MotorMode.BRAKE)
              .withStatorCurrentLimit(Amps.of(CURRENT_LIMIT))
              .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH));

  private final Elevator elevator =
      new Elevator(
          new ElevatorConfig()
              .withCarriageWeight(CARRIAGE_MASS)
              .withHardLimits(MIN_HEIGHT, MAX_HEIGHT)
              .withTelemetry("Elevator", TelemetryVerbosity.HIGH),
          motor);

  private final YamsSysId sysId =
      new YamsSysId(
          motor,
          this,
          "elevator",
          new SysIdRoutine.Config(SYSID_RAMP_RATE, SYSID_STEP_VOLTAGE, SYSID_TIMEOUT));

  public ElevatorSubsystem() {
    // Sem nenhum comando usando o elevador, ele volta para baixo e fica segurando.
    setDefaultCommand(holdHeight(LOW_HEIGHT));
  }

  /** Vai para a altura e FICA lá segurando (não termina sozinho: use em botões/whileTrue). */
  public Command holdHeight(Distance height) {
    return elevator.setHeight(height);
  }

  /** Vai para a altura e TERMINA quando chegar (use em sequências/autônomo). */
  public Command goToHeight(Distance height) {
    return elevator.runTo(height, TOLERANCE);
  }

  public Distance getHeight() {
    return elevator.getHeight();
  }

  /** Está dentro da tolerância dessa altura? */
  public boolean atHeight(Distance height) {
    return getHeight().isNear(height, TOLERANCE);
  }

  /** SysId quase-estático (tensão subindo devagar). Segure o botão; solte para parar. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  /** SysId dinâmico (degrau de tensão). Segure o botão; solte para parar. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  @Override
  public void periodic() {
    elevator.updateTelemetry();
  }

  @Override
  public void simulationPeriodic() {
    elevator.simIterate();
  }
}
