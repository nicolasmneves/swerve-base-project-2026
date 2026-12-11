package frc.robot.constants;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

/** Intake de rolete: 1 NEO 550, redução 3:1, sensor digital (beam break) na porta 0. */
public final class IntakeConstants {
  private IntakeConstants() {}

  public static final int MOTOR_ID = 12;
  public static final int SENSOR_PORT = 0;
  public static final boolean MOTOR_INVERTED = false; // troque se o rolete girar ao contrário
  public static final double CURRENT_LIMIT = 30; // ampères (NEO 550 esquenta rápido)

  /**
   * O que o sensor lê quando TEM peça. Beam break comum: o feixe é cortado = false. Se o seu
   * sensor for ao contrário, troque para true.
   */
  public static final boolean SENSOR_VALUE_WITH_PIECE = false;

  // ---- Física (só usada na simulação) ----
  public static final double GEAR_RATIO = 3.0;
  public static final Distance ROLLER_RADIUS = Inches.of(1.0);
  public static final Mass ROLLER_MASS = Kilograms.of(0.3);

  // ---- Tensões (positivo = para dentro) ----
  public static final Voltage COLLECT_VOLTAGE = Volts.of(8);
  public static final Voltage EJECT_VOLTAGE = Volts.of(-6);
  public static final Voltage FEED_VOLTAGE = Volts.of(10);
  /** Depois que o sensor para de ver a peça, o feed() gira mais este tempo. */
  public static final Time FEED_EXTRA_TIME = Seconds.of(0.2);

  // ---- Peça de mentira da simulação ----
  public static final Time SIM_TIME_TO_GRAB = Seconds.of(0.6);
  public static final Time SIM_TIME_TO_RELEASE = Seconds.of(0.3);
}
