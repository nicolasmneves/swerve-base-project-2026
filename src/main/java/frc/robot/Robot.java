package frc.robot;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Ciclo de vida do robô (a cada 20 ms). Quase nada mora aqui: os subsystems e os botões ficam no
 * RobotContainer. O periodic() de cada subsystem é chamado AUTOMATICAMENTE pelo CommandScheduler.
 */
public class Robot extends TimedRobot {
  private final RobotContainer robotContainer;
  private Command autonomousCommand;

  public Robot() {
    // Grava tudo (NetworkTables + Driver Station) em logs/*.wpilog: abra no AdvantageScope.
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // Roda os periodic() dos subsystems (na ordem em que foram criados) e os comandos ativos.
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    robotContainer.setMotorBrake(true);
  }

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    // O autônomo para quando o teleop começa.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  @Override
  public void testInit() {
    // Modo Test da Driver Station: usado para o SysId (veja RobotContainer).
    CommandScheduler.getInstance().cancelAll();
  }
}
