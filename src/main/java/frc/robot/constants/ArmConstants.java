package frc.robot.constants;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;

/** Braço (pivot): 1 NEO, redução 100:1, 0,5 m, 3 kg. 0° = horizontal, 90° = em pé. */
public final class ArmConstants {
  private ArmConstants() {}

  public static final int MOTOR_ID = 11;
  public static final int MOTOR_COUNT = 1;
  public static final double CURRENT_LIMIT = 40; // ampères

  // ---- Física ----
  public static final double GEAR_RATIO = 100.0;
  public static final Distance ARM_LENGTH = Meters.of(0.5);
  public static final Mass ARM_MASS = Kilograms.of(3.0);
  public static final Angle MIN_ANGLE = Degrees.of(-30);
  public static final Angle MAX_ANGLE = Degrees.of(110);
  public static final Angle TOLERANCE = Degrees.of(2);

  // ---- Controle ----
  // ATENÇÃO ÀS UNIDADES: o feedforward usa RADIANOS, mas o PID do braço no YAMS usa ROTAÇÕES.
  public static final double KS = 0.0;
  public static final double KG = 0.35; // volts para segurar na horizontal
  public static final double KV = 2.02; // volts por rad/s
  public static final double KA = 0.0;
  public static final double KP = 8.0 * 2 * Math.PI; // 8 V/rad -> V por rotação
  public static final double KD = 0.2 * 2 * Math.PI; // 0,2 V/(rad/s) -> V por (rotação/s)
  public static final AngularVelocity MAX_VELOCITY = RadiansPerSecond.of(3.0);
  public static final AngularAcceleration MAX_ACCELERATION = RadiansPerSecondPerSecond.of(8.0);
  // Perfil exponencial (roda no roboRIO). Menos volts = movimento mais suave.
  public static final Voltage PROFILE_VOLTAGE = Volts.of(8);

  // ---- Ângulos nomeados (troque pelos nomes do jogo do ano) ----
  public static final Angle INTAKE_ANGLE = Degrees.of(-25);
  public static final Angle STOWED_ANGLE = Degrees.of(90);
  public static final Angle SCORE_ANGLE = Degrees.of(40);

  // ---- SysId: menores que os do elevador (o braço anda mais com a mesma tensão) ----
  public static final Velocity<VoltageUnit> SYSID_RAMP_RATE = Volts.of(0.5).per(Second);
  public static final Voltage SYSID_STEP_VOLTAGE = Volts.of(1.0);
  public static final Time SYSID_TIMEOUT = Seconds.of(3);
}
