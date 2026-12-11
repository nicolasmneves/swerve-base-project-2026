# frc-2026-padrao — branch `arm`

Código padrão para **roboRIO** (WPILib 2026, Command-Based). Base + **braço (pivot)**.

## Braço (`subsystems/ArmSubsystem.java`, `constants/ArmConstants.java`)

YAMS `Arm`: PID + perfil exponencial (roda no roboRIO) + `ArmFeedforward` (kG compensa a gravidade conforme o ângulo) + soft limits + física simulada. Padrão: 1 NEO (SPARK MAX, ID 11), 100:1, braço de 0,5 m e 3 kg, de -30° a 110°. **0° = horizontal**, 90° = em pé.

⚠️ Unidades: o PID do braço é em **rotações** (`KP = 8 V/rad × 2π`). O feedforward é em radianos.

- `holdAngle(ângulo)`: vai e **fica** (botões).
- `goToAngle(ângulo)`: vai e **termina** ao chegar.
- `atAngle(ângulo)`, `getAngle()`.
- Comando padrão: volta para `STOWED_ANGLE` (90°).
- **Botões (Teleop):** direcional cima = guardado (90°), baixo = coleta (-25°), direita = pontuar (40°).
- **SysId (Test):** direcional cima/direita = sobe, baixo/esquerda = desce; **RB** leva para baixo antes.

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
