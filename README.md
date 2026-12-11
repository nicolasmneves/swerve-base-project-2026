# frc-2026-padrao — branch `intake`

Código padrão para **roboRIO** (WPILib 2026, Command-Based). Base + **intake de rolete com sensor**.

## Intake (`subsystems/IntakeSubsystem.java`, `constants/IntakeConstants.java`)

Rolete em **tensão** (sem PID), com sensor de peça (beam break) na DIO 0. Padrão: 1 NEO 550 (SPARK MAX, ID 12), 3:1, limite de 30 A.

- `collect()`: puxa até o sensor ver a peça e **termina**.
- `eject()`: cospe enquanto segurar.
- `feed()`: empurra a peça para fora (para o shooter) e termina `FEED_EXTRA_TIME` depois que ela sai.
- `hasPiece` (Trigger) / `hasPiece()`: tem peça?
- Comando padrão: parado.
- **Botões (Teleop):** RB = coletar, LT = cuspir. O controle **vibra** quando pega uma peça.
- **Simulação:** o sensor é falso: a "peça" entra depois de `SIM_TIME_TO_GRAB` coletando e sai depois de `SIM_TIME_TO_RELEASE` alimentando.
- `SENSOR_VALUE_WITH_PIECE`: troque se o seu sensor der `true` com peça.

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
