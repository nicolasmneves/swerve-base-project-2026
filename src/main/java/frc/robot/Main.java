package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Não mexa aqui: só diz ao WPILib qual é a classe do robô. */
public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
