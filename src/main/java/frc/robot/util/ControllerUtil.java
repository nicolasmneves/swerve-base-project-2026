package frc.robot.util;

import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

/** Atalhos para o controle do piloto. */
public final class ControllerUtil {
  private ControllerUtil() {}

  /** Vibra o controle por alguns segundos (não usa nenhum subsystem). */
  public static Command rumble(XboxController hid, double seconds) {
    return Commands.startEnd(
            () -> hid.setRumble(RumbleType.kBothRumble, 1),
            () -> hid.setRumble(RumbleType.kBothRumble, 0))
        .withTimeout(seconds)
        .withName("Rumble");
  }
}
