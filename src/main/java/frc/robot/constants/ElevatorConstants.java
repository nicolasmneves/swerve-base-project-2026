package frc.robot.constants;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;

/** Elevador: 2 NEOs, redução 10:1, tambor de 1" de raio, carro de 6 kg, 1,2 m de curso. */
public final class ElevatorConstants {
  private ElevatorConstants() {}

  public static final int MOTOR_ID = 10;
  public static final int MOTOR_COUNT = 2; // o 2º é seguidor (mesma força na física)
  public static final double CURRENT_LIMIT = 40; // ampères

  // ---- Física ----
  public static final double GEAR_RATIO = 10.0;
  public static final Distance DRUM_RADIUS = Inches.of(1.0);
  public static final Distance DRUM_CIRCUMFERENCE = DRUM_RADIUS.times(2 * Math.PI);
  public static final Mass CARRIAGE_MASS = Kilograms.of(6.0);
  public static final Distance MIN_HEIGHT = Meters.of(0.0);
  public static final Distance MAX_HEIGHT = Meters.of(1.2);
  public static final Distance TOLERANCE = Meters.of(0.02);

  // ---- Controle (kG/kV medidos para a física acima: refaça com SysId no robô novo) ----
  public static final double KS = 0.0;
  public static final double KG = 0.35; // volts para segurar o peso
  public static final double KV = 7.96; // volts por m/s
  public static final double KA = 0.0;
  public static final double KP = 40.0; // volts por metro de erro
  public static final double KD = 0.0;
  // Perfil exponencial (roda no roboRIO): o YAMS calcula a velocidade máxima a partir do motor,
  // da massa e do tambor. Menos volts = movimento mais suave/lento. 8 V ~ 1 m/s.
  public static final Voltage PROFILE_VOLTAGE = Volts.of(8);

  // ---- Alturas nomeadas (troque pelos nomes do jogo do ano) ----
  public static final Distance LOW_HEIGHT = Meters.of(0.0);
  public static final Distance MID_HEIGHT = Meters.of(0.30);
  public static final Distance HIGH_HEIGHT = Meters.of(0.90);

  // ---- SysId: pequenos de propósito (só 1,2 m de curso) ----
  public static final Velocity<VoltageUnit> SYSID_RAMP_RATE = Volts.of(1).per(Second);
  public static final Voltage SYSID_STEP_VOLTAGE = Volts.of(1.5);
  public static final Time SYSID_TIMEOUT = Seconds.of(3);
}
