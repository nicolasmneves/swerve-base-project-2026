package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.constants.ArmConstants.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.YamsSysId;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

/**
 * Braço (pivot) com YAMS. 0° = horizontal, 90° = em pé. Feedforward de braço (kG * cos θ): segura o
 * peso em qualquer ângulo. Os valores ficam em ArmConstants.
 *
 * <p>Trocar de motor: troque o SparkWrapper/SparkMax por TalonFXWrapper/TalonFX (Kraken) e o
 * DCMotor.getNEO por DCMotor.getKrakenX60. O resto continua igual.
 */
public class ArmSubsystem extends SubsystemBase {

  private final SmartMotorController motor =
      new SparkWrapper(
          new SparkMax(MOTOR_ID, MotorType.kBrushless),
          DCMotor.getNEO(MOTOR_COUNT),
          new SmartMotorControllerConfig(this)
              .withControlMode(ControlMode.CLOSED_LOOP)
              .withGearing(new MechanismGearing(GearBox.fromReductionStages(GEAR_RATIO)))
              .withMomentOfInertia(ARM_LENGTH, ARM_MASS) // braço gira: precisa da inércia
              .withClosedLoopController(KP, 0, KD)
              .withExponentialProfile(PROFILE_VOLTAGE, MAX_VELOCITY, MAX_ACCELERATION)
              .withFeedforward(new ArmFeedforward(KS, KG, KV, KA))
              .withSoftLimits(MIN_ANGLE, MAX_ANGLE)
              .withStartingPosition(STOWED_ANGLE) // onde o braço está ao ligar o robô
              .withIdleMode(MotorMode.BRAKE)
              .withStatorCurrentLimit(Amps.of(CURRENT_LIMIT))
              .withTelemetry("ArmMotor", TelemetryVerbosity.HIGH));

  private final Arm arm =
      new Arm(
          new ArmConfig()
              .withLength(ARM_LENGTH)
              .withHardLimits(MIN_ANGLE, MAX_ANGLE) // obrigatório no YAMS
              .withTelemetry("Arm", TelemetryVerbosity.HIGH),
          motor);

  private final YamsSysId sysId =
      new YamsSysId(
          motor, this, "arm", new SysIdRoutine.Config(SYSID_RAMP_RATE, SYSID_STEP_VOLTAGE, SYSID_TIMEOUT));

  public ArmSubsystem() {
    // Sem nenhum comando usando o braço, ele volta para a posição guardada.
    setDefaultCommand(holdAngle(STOWED_ANGLE));
  }

  /** Vai para o ângulo e FICA lá segurando (não termina sozinho: use em botões/whileTrue). */
  public Command holdAngle(Angle angle) {
    return arm.setAngle(angle);
  }

  /** Vai para o ângulo e TERMINA quando chegar (use em sequências/autônomo). */
  public Command goToAngle(Angle angle) {
    return arm.runTo(angle, TOLERANCE);
  }

  public Angle getAngle() {
    return arm.getAngle();
  }

  /** Está dentro da tolerância desse ângulo? */
  public boolean atAngle(Angle angle) {
    return getAngle().isNear(angle, TOLERANCE);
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
    arm.updateTelemetry();
  }

  @Override
  public void simulationPeriodic() {
    arm.simIterate();
  }
}
