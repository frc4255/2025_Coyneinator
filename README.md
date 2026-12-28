# Coyneinator: FRC Team 4255's 2025 Robot Code

Java/WPILib code for the Robodores' 2025 *REEFSCAPE* robot: a swerve drive with a pivoting elevator arm, a two-axis differential wrist, and a ground intake, for handling coral and algae.

This version is the offseason rebuild. Its main idea is that **robot movement is guided through a set of nodes to ensure that subsystems are unable to damage eachother**. A driver or autonomous command asks for "Score L4 Back"; the code then determines the set of "nodes" the robot must go through to reach that.

> **Which version is this?** `main` has the offseason 2025 code.

## How it works

```mermaid
flowchart LR
    D["Driver or autonomous"] -->|"position name"| S["RobotSupervisor"]
    P["PathCreator.py"] -->|"graph_data.json"| M
    S --> M["SubsystemManager<br/>steps through positions"]
    M --> A["Pivot, elevator,<br/>wrist, ground intake"]
    A --> IO{"IO layer"}
    IO --> R["Real motors"]
    IO --> X["Simulation"]
    A --> V["3D view in<br/>AdvantageScope"]
```

### Moving the arm with a position graph

Five joints are commanded through this system: pivot, elevator, wrist pitch, wrist roll, and ground intake. `PathCreator.py` defines 25 named positions and the 47 allowed moves between them. It uses breadth-first search to find the shortest route between every pair and saves the results to `graph_data.json`.

On the robot, `SubsystemManager` looks up the route and moves to each 'node' until it reaches the final desired 'node'. It goes to the next one only when all five joints are within tolerance. For example, going from `Waiting to Score` to `Score L4 Back` passes through an intermediate position first to avoid collision of subsystems.

**To add or change a position:**

1. Edit `SETPOINTS`, `node_names,` and `edge_pairs` in `PathCreator.py`. Angles are in radians and elevator height is in meters.
2. Run `python PathCreator.py` from the repository's main folder.
3. Commit the updated `src/main/deploy/graph_data.json`.

### Real and simulated robots are both supported

Each mechanism has an IO interface with a real and a simulated version. Regardless of which is chosen, the code will still operate the same.

`SuperstructureVisualizer` turns joint positions into 3D poses. These are passed to AdvantageScope, which displays a CAD model of the robot that has positional modifications based on the code output. This functions for both simulated and real-robot data. The model is included in `Robot_Assets`.

### Knowing where the robot is

`Swerve` combines wheel odometry and the gyro with AprilTag estimates from four PhotonVision cameras. An estimate is rejected if it is off the field, too far above or below the floor, or relies on an ambiguous tag.

`ReefAutoAlign` finds the closest reef branch and calculates the speeds needed to line up with it.

### Custom trajectories

Alongside Choreo paths, the robot can follow paths from our own JSON format, which makes it possible to test other trajectory generators. Each file has a list of positions and a total time for each section. `JsonTrajectoryFollower` finds where the robot should be on the path at each moment, and PID controllers for x, y, and heading drive it there.

**Simulated result:** on the included 6.9 m circle path, the robot stayed within 2.5 cm of the path and finished in 5.6 s, including pauses. This simulation assumes ideal wheels, with no slip or motor lag, so expect larger errors on a real robot.

## Run it in simulation

You need [WPILib 2025](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html), which includes Java and AdvantageScope.

```bash
git clone https://github.com/frc4255/2025_Coyneinator.git
cd 2025_Coyneinator
./gradlew simulateJava
```

**See it in 3D:**

1. In AdvantageScope, click `App` > `Use Custom Assets Folder` and choose this repository's `Robot_Assets` folder.
2. Connect to the simulator and open a **3D Field** tab.
3. Add `Swerve/Pose` as a robot and choose the **Coyneinator** model.
4. Add `FinalComponentPoses` to that robot as its components.

`GoalComponentPoses` shows where the arm is trying to go.

**Run the tests:** `./gradlew test`

## Deploy to a robot

Check `teamNumber` in `.wpilib/wpilib_preferences.json` first. It must match your roboRIO; ours is 4255. Then connect to the robot and run `./gradlew deploy`.

### Driver controls (Xbox controller, port 0)

| Input | Action |
|---|---|
| Left stick | Drive |
| Right stick, left/right | Rotate |
| Back | Reset heading |
| A | Move the arm to `Idle` |
| Right bumper (hold) | Lower the ground intake and run its rollers. It retracts on release or when motor current passes 15 A |
| Left bumper (hold) | Move the ground intake to its middle position and run the rollers. It retracts on release |

## Design decisions

| Decision | Benefit | Cost |
|---|---|---|
| **Moving through a graph of positions** | all motion is intended and tested by us ahead of competition | A new position is significantly more complex to implement due to how it interacts with the rest of the nodes |
| **Precomputed paths between nodes** | The robot only does a lookup, and routes can be reviewed in the JSON | The JSON must be regenerated after each change, and the routes are unchangeable without redeploying code to the robot |
| **I/O Abstraction** | the code logic is the same whether run in simulation or teleoperated modes | Each mechanism needs an interface, and two implementations for I/O. Writing subsystems thus becomes more complex |
| **Following any JSON path** | Any tool that can write positions and times can create an autonomous path | Each section runs at a constant speed, with no acceleration limits, meaning motion profiles must be calculated and applied by the path creation tool |

## Known limitations

- **Most scoring options are not used** Commands for scoring, reef alignment, human player pickup, and climbing exist in `RobotContainer`, but are unbound as they were unused for various reasons during our competition season.
- **The arm's safety limits are turned off.** `Constraints` is tested, but `SubsystemManager` currently bypasses it. Only the position graph guides the arm.

## Repository layout

| Path | Contents |
|---|---|
| `PathCreator.py` | Arm positions, allowed moves and route calculation |
| `src/main/java/frc/robot/RobotContainer.java` | Subsystems, controls and autonomous options |
| `src/main/java/frc/robot/SubsystemManager.java` | Commands the arm through the selected route |
| `src/main/java/frc/robot/superstructure/` | Supervisor, game piece tracking and safety limits |
| `src/main/java/frc/robot/subsystems/` | Mechanisms with real and simulated IO, plus vision |
| `src/main/java/frc/robot/autoalign/` | Reef alignment |
| `src/main/java/frc/robot/visualization/` | 3D poses for AdvantageScope |
| `src/main/java/frc/lib/util/customTrajectoryInterpreter/` | Custom path loader |
| `src/main/deploy/` | Position graph, Choreo paths and custom paths |
| `Robot_Assets/` | Robot model for AdvantageScope |

Some files in `commands/` and `autos/` are from the season version and still use the older position names.

## Credits

Built by FRC Team 4255, the Robodores. Main contributors to this version:

- **[Radmehr](https://github.com/RadmehrT):** Programming Lead
- **Mikayla Fisher:** Director of Engineering
- **kai-slothz:** Programmer

Uses [WPILib](https://wpilib.org), [AdvantageKit](https://docs.advantagekit.org), [PhotonVision](https://photonvision.org), [Choreo](https://choreo.autos) and [CTRE Phoenix](https://docs.ctr-electronics.com).

