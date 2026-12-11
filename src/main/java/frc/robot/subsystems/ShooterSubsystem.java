package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.constants.ShooterConstants.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

/**
 * Shooter de volante (flywheel) com controle de VELOCIDADE: feedforward (kV: quantos volts para cada
 * RPM) + PID (corrige quando a peça passa e o volante perde velocidade). Os valores ficam em
 * ShooterConstants.
 *
 * <p>Trocar de motor: troque o SparkWrapper/SparkMax por TalonFXWrapper/TalonFX (Kraken) e o
 * DCMotor.getNEO por DCMotor.getKrakenX60. O resto continua igual.
 */
public class ShooterSubsystem extends SubsystemBase {

  private final SmartMotorController motor =
      new SparkWrapper(
          new SparkMax(MOTOR_ID, MotorType.kBrushless),
          DCMotor.getNEO(MOTOR_COUNT),
          new SmartMotorControllerConfig(this)
              .withControlMode(ControlMode.CLOSED_LOOP)
              .withGearing(new MechanismGearing(GearBox.fromReductionStages(GEAR_RATIO)))
              .withMomentOfInertia(WHEEL_RADIUS, WHEEL_MASS)
              .withClosedLoopController(KP, 0, 0)
              .withFeedforward(new SimpleMotorFeedforward(KS, KV, KA))
              .withMotorInverted(MOTOR_INVERTED)
              .withIdleMode(MotorMode.COAST) // volante pesado: deixa parar sozinho
              .withStatorCurrentLimit(Amps.of(CURRENT_LIMIT))
              .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH));

  private final FlyWheel flywheel =
      new FlyWheel(
          new FlyWheelConfig()
              .withDiameter(WHEEL_RADIUS.times(2))
              .withTelemetry("Shooter", TelemetryVerbosity.HIGH),
          motor);

  public ShooterSubsystem() {
    // Sem nenhum comando usando o shooter, ele DESLIGA (sem frear: o volante para sozinho).
    setDefaultCommand(
        startRun(motor::stopClosedLoopController, () -> motor.setVoltage(Volts.of(0)))
            .withName("Shooter Off"));
  }

  /** Gira nesta velocidade e FICA girando (use com whileTrue, ou durante uma sequência). */
  public Command spin(AngularVelocity velocity) {
    return flywheel.run(velocity);
  }

  /** Acelera até a velocidade e TERMINA quando chegar (use antes de alimentar a peça). */
  public Command spinUp(AngularVelocity velocity) {
    return flywheel.runTo(velocity, TOLERANCE);
  }

  /** Está dentro da tolerância dessa velocidade? (pronto para atirar) */
  public boolean atSpeed(AngularVelocity velocity) {
    return getVelocity().isNear(velocity, TOLERANCE);
  }

  public AngularVelocity getVelocity() {
    return flywheel.getSpeed();
  }

  /** Velocidade em RPM (para telemetria). */
  public double getRpm() {
    return getVelocity().in(RPM);
  }

  @Override
  public void periodic() {
    flywheel.updateTelemetry();
  }

  @Override
  public void simulationPeriodic() {
    flywheel.simIterate();
  }
}
