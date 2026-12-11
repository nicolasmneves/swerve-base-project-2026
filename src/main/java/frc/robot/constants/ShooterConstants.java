package frc.robot.constants;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;

/** Shooter de volante: 2 NEOs, 1:1, rodas de 4" (raio 2"). */
public final class ShooterConstants {
  private ShooterConstants() {}

  public static final int MOTOR_ID = 13;
  public static final int MOTOR_COUNT = 2; // o 2º é seguidor (mesma força na física)
  public static final boolean MOTOR_INVERTED = false;
  public static final double CURRENT_LIMIT = 60; // ampères

  // ---- Física ----
  public static final double GEAR_RATIO = 1.0;
  public static final Distance WHEEL_RADIUS = Inches.of(2.0);
  public static final Mass WHEEL_MASS = Kilograms.of(1.0);

  // ---- Controle (unidades do YAMS: volts por ROTAÇÃO POR SEGUNDO do volante) ----
  public static final double KS = 0.0;
  public static final double KV = 12.0 / (5676.0 / 60.0); // NEO: 12 V = 5676 RPM livre
  public static final double KA = 0.0;
  public static final double KP = 0.05;
  public static final AngularVelocity TOLERANCE = RPM.of(100);

  // ---- Velocidades nomeadas (troque pelas do jogo do ano) ----
  public static final AngularVelocity SHOT_RPM = RPM.of(3500);
  public static final AngularVelocity CLOSE_SHOT_RPM = RPM.of(2000);
}
