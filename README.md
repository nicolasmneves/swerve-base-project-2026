# frc-2026-padrao — branch `elevator`

Código padrão para **roboRIO** (WPILib 2026, Command-Based). Base + **elevador**.

## Elevador (`subsystems/ElevatorSubsystem.java`, `constants/ElevatorConstants.java`)

YAMS `Elevator`: PID + perfil exponencial (roda no roboRIO) + `ElevatorFeedforward` + soft limits + física simulada. Padrão: 2 NEOs (SPARK MAX, ID 10), 10:1, tambor de 1", carro de 6 kg, 0 a 1,2 m.

- `holdHeight(altura)`: vai e **fica** (botões).
- `goToHeight(altura)`: vai e **termina** ao chegar (autônomo / sequências).
- `atHeight(altura)`, `getHeight()`.
- Comando padrão: volta para `LOW_HEIGHT`.
- **Botões (Teleop):** Y = `HIGH_HEIGHT`, B = `MID_HEIGHT`, A = `LOW_HEIGHT`.
- **SysId (Test):** Y/B = sobe (quasistatic/dynamic), A/X = desce; **LB** leva para cima antes de testar a descida.
- `PROFILE_VOLTAGE` controla a velocidade do perfil (menos volts = mais suave).
- Trocar para Kraken: `SparkWrapper`/`SparkMax` → `TalonFXWrapper`/`TalonFX` e `DCMotor.getNEO` → `DCMotor.getKrakenX60`.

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
