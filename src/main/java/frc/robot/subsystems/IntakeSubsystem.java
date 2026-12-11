package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.constants.IntakeConstants.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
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
 * Intake de rolete + sensor de peça (beam break ou outro sensor digital). O rolete roda em TENSÃO
 * (malha aberta): intake não precisa de velocidade exata, precisa de força para puxar a peça.
 *
 * <p>Os valores ficam em IntakeConstants.
 */
public class IntakeSubsystem extends SubsystemBase {

  private final SmartMotorController motor =
      new SparkWrapper(
          new SparkMax(MOTOR_ID, MotorType.kBrushless),
          DCMotor.getNeo550(1),
          new SmartMotorControllerConfig(this)
              .withControlMode(ControlMode.OPEN_LOOP)
              .withGearing(new MechanismGearing(GearBox.fromReductionStages(GEAR_RATIO)))
              .withMomentOfInertia(ROLLER_RADIUS, ROLLER_MASS)
              .withMotorInverted(MOTOR_INVERTED)
              .withIdleMode(MotorMode.COAST)
              .withStatorCurrentLimit(Amps.of(CURRENT_LIMIT))
              .withTelemetry("IntakeMotor", TelemetryVerbosity.HIGH));

  /** O YAMS trata o rolete como um "volante" (FlyWheel): dá a telemetria e a física simulada. */
  private final FlyWheel roller =
      new FlyWheel(new FlyWheelConfig().withTelemetry("Intake", TelemetryVerbosity.HIGH), motor);

  private final DigitalInput sensor = new DigitalInput(SENSOR_PORT);

  /** Verdadeiro enquanto o sensor vê uma peça (dá para ligar em botões: hasPiece.onTrue(...)). */
  public final Trigger hasPiece = new Trigger(this::hasPiece);

  private Voltage appliedVoltage = Volts.of(0);

  public IntakeSubsystem() {
    // Sem nenhum comando usando o intake, o rolete fica parado.
    setDefaultCommand(runVoltage(Volts.of(0)).withName("Intake Stopped"));
  }

  /** O sensor está vendo uma peça? */
  public boolean hasPiece() {
    return sensor.get() == SENSOR_VALUE_WITH_PIECE;
  }

  /** Gira para dentro até o sensor ver a peça e TERMINA. Se já tem peça, termina na hora. */
  public Command collect() {
    return runVoltage(COLLECT_VOLTAGE)
        .until(this::hasPiece)
        .finallyDo(() -> setVoltage(Volts.of(0)))
        .withName("Collect");
  }

  /** Gira para fora enquanto o comando rodar (use com whileTrue). */
  public Command eject() {
    return runVoltage(EJECT_VOLTAGE).withName("Eject");
  }

  /**
   * Empurra a peça para frente (ex.: para dentro do shooter) até o sensor parar de vê-la, gira mais
   * um pouquinho para garantir e TERMINA.
   */
  public Command feed() {
    return Commands.sequence(
            runVoltage(FEED_VOLTAGE).until(() -> !hasPiece()),
            runVoltage(FEED_VOLTAGE).withTimeout(FEED_EXTRA_TIME.in(Seconds)))
        .finallyDo(() -> setVoltage(Volts.of(0)))
        .withName("Feed");
  }

  /** Gira com esta tensão enquanto o comando rodar (positivo = para dentro). */
  public Command runVoltage(Voltage voltage) {
    return run(() -> setVoltage(voltage));
  }

  private void setVoltage(Voltage voltage) {
    appliedVoltage = voltage;
    motor.setVoltage(voltage);
  }

  /** Velocidade do rolete em rotações por segundo (positivo = para dentro). */
  public double getVelocityRps() {
    return roller.getSpeed().in(RotationsPerSecond);
  }

  @Override
  public void periodic() {
    roller.updateTelemetry();
  }

  // ---- Simulação: não existe peça de verdade, então fingimos uma ----
  private final DIOSim sensorSim = RobotBase.isSimulation() ? new DIOSim(sensor) : null;
  private boolean simHasPiece = false;
  private double simSpinTime = 0;

  /**
   * Chamado pela simulação a cada 20 ms. Sem peça: girar para DENTRO por SIM_TIME_TO_GRAB "pega" uma
   * peça. Com peça: girar para qualquer lado por SIM_TIME_TO_RELEASE "solta" a peça.
   */
  @Override
  public void simulationPeriodic() {
    roller.simIterate();
    double volts = appliedVoltage.in(Volts);
    boolean spinningRightWay = simHasPiece ? Math.abs(volts) > 1 : volts > 1;
    simSpinTime = spinningRightWay ? simSpinTime + 0.02 : 0;
    var limit = simHasPiece ? SIM_TIME_TO_RELEASE : SIM_TIME_TO_GRAB;
    if (simSpinTime >= limit.in(Seconds)) {
      simHasPiece = !simHasPiece;
      simSpinTime = 0;
    }
    sensorSim.setValue(simHasPiece ? SENSOR_VALUE_WITH_PIECE : !SENSOR_VALUE_WITH_PIECE);
  }
}
