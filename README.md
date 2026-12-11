# frc-2026-padrao — branch `shooter`

Código padrão para **roboRIO** (WPILib 2026, Command-Based). Base + **shooter de volante (flywheel)**.

## Shooter (`subsystems/ShooterSubsystem.java`, `constants/ShooterConstants.java`)

YAMS `FlyWheel` com controle de **velocidade**: `SimpleMotorFeedforward` (kV) + PID. Padrão: 2 NEOs (SPARK MAX, ID 13), 1:1, rodas de 4".

⚠️ Unidades: kV em volts por **rotação por segundo** do volante (`12 / (5676/60)` para NEO 1:1).

- `spin(rpm)`: gira e **fica** girando.
- `spinUp(rpm)`: acelera e **termina** quando chega (use antes de alimentar a peça).
- `atSpeed(rpm)`, `getRpm()`.
- Comando padrão: desligado, sem frear (o volante para sozinho).
- **Botões (Teleop):** RT = `SHOT_RPM` (3500), X = `CLOSE_SHOT_RPM` (2000), enquanto segurar.

**Com a branch intake junto**, o tiro completo fica:

```java
shooter.spinUp(SHOT_RPM)
    .andThen(intake.feed().deadlineFor(shooter.spin(SHOT_RPM)))
```

Para o PathPlanner: `NamedCommands.registerCommand("shoot", ...)` com esse comando, antes do `buildAutoChooser()`.

## O que tem em TODAS as branches (base)

| Parte | Onde |
|---|---|
| Swerve (YAGSL) + odometria + simulação | `subsystems/SwerveSubsystem.java` + JSON em `src/main/deploy/swerve` |
| Visão (Limelight 3G frente + 3A trás, MegaTag2) | `subsystems/VisionSubsystem.java` + `constants/VisionConstants.java` |
| Autônomos do PathPlanner (seletor "Auto Chooser") | `src/main/deploy/pathplanner` |
| Botões | `RobotContainer.configureBindings()` |
| Constantes (com unidades) | `constants/Constants.java` e `constants/<Subsystem>Constants.java` |

**Controle (porta 0):** analógico esquerdo anda, analógico direito aponta a frente do robô (`HEADING_MODE`), **LB** trava em X, **Start** zera o gyro.

## Juntando subsystems

```powershell
git checkout -b robot-2026 elevator
git merge arm
git merge intake
```

O `.gitattributes` junta sozinho o `RobotContainer.java` e o `Robot.java`; só o `README.md` costuma dar conflito. Depois rode `./gradlew build`.

| Branch | Campo no RobotContainer | Botões (Teleop) | SysId (modo Test) | ID CAN |
|---|---|---|---|---|
| main | `drivebase`, `vision` | analógicos, LB, Start | – | ver JSON |
| elevator | `elevator` | Y / B / A | LB, Y / B / A / X | 10 |
| arm | `arm` | direcional cima / baixo / direita | RB, direcional | 11 |
| intake | `intake` | RB, LT | – | 12 (sensor: DIO 0) |
| shooter | `shooter` | RT, X | – | 13 |

## SysId (achar kS/kG/kV de verdade)

1. Driver Station em **Test** e habilite.
2. Segure cada botão até o mecanismo parar (os soft limits cortam o teste sozinhos).
3. Pegue o log (`.wpilog`) do roboRIO, abra no **SysId** da WPILib e copie kS/kG/kV para as constantes.

## Rodando

WPILib 2026 VS Code → *Simulate Robot Code* (Sim GUI em **Teleoperated**) ou *Deploy Robot Code*. Veja tudo no AdvantageScope. Pelo terminal: `./gradlew build` (com `JAVA_HOME` = `C:\Users\Public\wpilib\2026\jdk`).
