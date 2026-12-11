# FRC Base Robot Project 2026

Projeto base de **robô FRC** para o **roboRIO** (WPILib 2026), feito para servir como fundação reutilizável para testar **antes da temporada principal** e nas próximas temporadas. Usa o **Command-Based (Commands v2)**, o mesmo que a equipe já conhece.

---

## Padrão de Commits

* `feat:` nova funcionalidade para o robô
* `chore:` pequena funcionalidade ou ajuste fino
* `fix:` correção de algum problema

---

## Visão Geral

O projeto já conta com:

* **Swerve Drive** (YAGSL) com odometria e simulação física (maple-sim)
* **Visão com Limelight** (YALL, MegaTag2): 3G na frente + 3A atrás, corrigindo a pose do robô
* **PathPlanner**: autônomos montados no app e escolhidos no Dashboard
* **Drive To Pose** (pathfinding do PathPlanner até uma pose)
* **Modo direção (heading)**: o analógico direito aponta para onde a frente do robô deve olhar
* **SysId no modo Test** da Driver Station (nas branches com mecanismo)

---

## Branches

Cada branch é esta base + **um** subsistema pronto, para juntar com `git merge` no começo da temporada:

| Branch | O que tem | Botões (Teleop) | SysId (modo Test) | ID CAN |
|---|---|---|---|---|
| `main` | swerve + visão + PathPlanner | analógicos, LB, Start | – | ver JSON |
| `elevator` | base + elevador | Y / B / A | LB, Y / B / A / X | 10 |
| `arm` | base + braço (pivot) | direcional cima / baixo / direita | RB, direcional | 11 |
| `intake` | base + intake de rolete com sensor | RB, LT | – | 12 (sensor: DIO 0) |
| `shooter` | base + shooter (flywheel) | RT, X | – | 13 |

Os botões e IDs não se repetem, então dá para juntar várias branches:

```powershell
git checkout -b robot-2026 elevator
git merge intake
git merge shooter
```

O `.gitattributes` faz o Git juntar sozinho o `RobotContainer.java` e o `Robot.java` (mantém as linhas dos dois lados). Normalmente só o `README.md` dá conflito (escolha qualquer lado). Depois do merge rode `./gradlew build`.

> Os botões normais usam `.and(teleop)` e os do SysId `.and(test)`. Por isso o mesmo botão pode fazer uma coisa no Teleop e outra no modo Test sem brigar.

---

## Arquitetura

```
Robot (TimedRobot)
 └── RobotContainer
      ├── SwerveSubsystem     (drivebase)
      ├── VisionSubsystem     (vision)  -> manda medições para o drivebase
      ├── <Mecanismos>        (só nas outras branches)
      ├── configureBindings() -> botões
      └── autoChooser         -> autônomos do PathPlanner
```

A **ordem** dos campos no `RobotContainer` importa: o `periodic()` roda na ordem em que os subsystems são criados (swerve → visão → mecanismos).

---

## Estrutura de Pastas

### `src/main/deploy`

```
deploy/
 ├── pathplanner/
 │   ├── settings.json          # massa, motores, módulos (Robot Config)
 │   ├── paths/                 # exampleOut, exampleBack
 │   └── autos/                 # Example Auto
 └── swerve/
     ├── swervedrive.json       # gyro (Pigeon 2, ID 5)
     ├── controllerproperties.json
     └── modules/
         ├── frontleft.json  frontright.json  backleft.json  backright.json
         ├── physicalproperties.json
         └── pidfproperties.json
```

### `src/main/java/frc/robot`

* **`subsystems/SwerveSubsystem.java`**
  * `driveFieldOriented(velocidade)`, `lock()` (rodas em X), `zeroGyro()` (na aliança vermelha vira 180°)
  * `driveToPose(pose)`: pathfinding do PathPlanner até a pose
  * `resetOdometry`, `getPose`, `addVisionMeasurement`, `setMotorBrake`
  * Configura o `AutoBuilder` do PathPlanner
* **`subsystems/VisionSubsystem.java`**
  * Para cada câmera: manda o giro do robô para a Limelight (MegaTag2) → pega a estimativa → **rejeita** (sem tag, girando rápido demais, tag longe demais) → manda para o swerve com desvio padrão `0,1 · dist² / nº de tags`
  * Publica `Vision/<câmera>/Status`, `Vision/Estimate`, `Vision/Truth` e `Vision/Error (m)` (simulação)
  * Na simulação, a `LimelightSim` gera as tags vistas a partir da posição "verdadeira" do maple-sim
* **`constants/Constants.java`**: `OperatorConstants` (porta, deadband, escalas, `HEADING_MODE`) e `DrivebaseConstants` (velocidade máxima, pose inicial, PID do PathPlanner, tolerâncias)
* **`constants/VisionConstants.java`**: câmeras (`FRONT` = 3G, `BACK` = 3A virada 180°), posição de cada uma no robô e limites de rejeição
* **`util/`**: `AllianceUtil.isRed()`, `ControllerUtil.rumble(controle, segundos)`
* **`RobotContainer.java`**: botões e escolha do autônomo
* **`Robot.java`**: liga o log (`DataLogManager`), roda o `CommandScheduler`, freia os motores ao desabilitar

---

## Controle (porta 0)

* **Analógico esquerdo**: anda (field-oriented, relativo à aliança)
* **Analógico direito**: aponta a frente do robô (`HEADING_MODE = true`) ou gira (`false`)
* **LB**: trava em X
* **Start**: zera o gyro

---

## Visão (Limelight)

* **MegaTag2**: o robô manda o próprio giro para a Limelight, que devolve uma pose bem mais estável que o MegaTag1.
* A rotação da visão **não** é usada (`THETA_STD_DEV` enorme): quem manda no giro é o gyro.
* Nomes no código: `limelight-front` e `limelight-back`. **Tem que ser igual ao nome configurado na interface da Limelight.**
* Para conferir no AdvantageScope (simulação): campo 2D com `Vision/Estimate` (robô) e `Vision/Truth` (fantasma), e gráfico de `Vision/Error (m)`.

---

## PathPlanner

* Abra a pasta do projeto no app **PathPlanner 2026**; ele lê `src/main/deploy/pathplanner`.
* Ajuste o **Robot Config** (massa, MOI, motores, módulos) para o robô de verdade.
* Cada arquivo em `autos/` aparece no seletor **"Auto Chooser"** do Dashboard.
* Comandos de mecanismos (ex.: coletar) entram como **Named Commands**: registre com `NamedCommands.registerCommand("nome", comando)` no `RobotContainer`, **antes** do `buildAutoChooser()`.

---

## Robô Novo: O Que Trocar

1. **Swerve:** os JSON de `deploy/swerve` (IDs, CANcoders, offsets, redução, PIDs). ⚠️ O YAGSL avisa que IDs CAN acima de 40 podem dar problema; os IDs atuais (50–56) vieram do robô antigo, então troque se puder.
2. **Visão:** posição de cada câmera em `VisionConstants` (frente/trás, altura, inclinação) e nome igual ao da interface da Limelight.
3. **PathPlanner:** Robot Config no app.
4. **Subsystems:** IDs, reduções e posições em `constants/<Subsystem>Constants.java`, depois rodar o SysId (modo Test).
5. **Número da equipe:** `.wpilib/wpilib_preferences.json` (está 10019).

---

## Rodando

* Precisa do **WPILib 2026** instalado (VS Code da WPILib).
* **Simulação:** *Simulate Robot Code*; na Sim GUI coloque em **Teleoperated**. Use o AdvantageScope (NetworkTables) para ver o campo.
* **Robô:** *Deploy Robot Code*.
* Pelo terminal: `./gradlew build` (se der *Unsupported class file major version*, aponte o `JAVA_HOME` para `C:\Users\Public\wpilib\2026\jdk`).

Feito com WPILib 2026, YAGSL, YAMS, YALL (Limelight) e PathPlannerLib.
