package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/** Atalhos para saber de que lado o robô está. Sem informação da DS, assume AZUL. */
public final class AllianceUtil {
  private AllianceUtil() {}

  public static boolean isRed() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
  }
}
