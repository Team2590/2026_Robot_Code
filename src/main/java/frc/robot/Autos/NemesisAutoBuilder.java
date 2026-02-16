package frc.robot.Autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.commands.Aim;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;

import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

public class NemesisAutoBuilder {

    private static final Map<String, Command> autoRegistry = new HashMap<>();

    private static SendableChooser<Command> autoChooser;

    private final String autoName;

    private final List<Command> commandSequence = new ArrayList<>();

    public static void initialize() {
        Logger.recordOutput("Auto/Builder/Status", "Initializing...");
        PathManager.initialize();

        autoChooser = new SendableChooser<>();
        autoChooser.setDefaultOption("None", Commands.none());
        SmartDashboard.putData("Auto Chooser", autoChooser);

        Logger.recordOutput("Auto/System/Initialized", true);
    }

    public static Command getSelectedAuto() {
        if (autoChooser == null) {
            return Commands.none();
        }
        Command selected = autoChooser.getSelected();
        return selected != null ? selected : Commands.none();
    }

    public static void registerAuto(String name, Command auto) {
        Logger.recordOutput("Auto/Builder/RegisteredAuto", name);
        autoRegistry.put(name, auto);
        if (autoChooser != null) {
            autoChooser.addOption(name, auto);
        }
    }

    public NemesisAutoBuilder(String autoName) {
        this.autoName = autoName;
    }

    public NemesisAutoBuilder startWith(Command pathCommand) {
        commandSequence.add(pathCommand);
        return this;
    }

    public NemesisAutoBuilder startWithPose(Pose2d targetPose) {
        return startWith(PathManager.pathfindToPose(targetPose));
    }

    public NemesisAutoBuilder thenPath(Command pathCommand) {
        commandSequence.add(pathCommand);
        return this;
    }

    public NemesisAutoBuilder thenPathfindTo(Pose2d targetPose) {
        commandSequence.add(PathManager.pathfindToPose(targetPose));
        return this;
    }

    public NemesisAutoBuilder thenAction(Command action) {
        commandSequence.add(action);
        return this;
    }

    /**
     * Adds a wait command.
     */
    public NemesisAutoBuilder thenWait(double seconds) {
        commandSequence.add(Commands.waitSeconds(seconds).withName("Wait_" + seconds + "s"));
        return this;
    }

    /**
     * Adds a deadline group where a command runs until another completes.
     */
    public NemesisAutoBuilder thenDeadline(Command deadline, Command... parallelCommands) {
        commandSequence.add(Commands.deadline(deadline, parallelCommands));
        return this;
    }

    /**
     * Builds the autonomous command.
     */
    public Command build() {
        if (commandSequence.isEmpty()) {
            Logger.recordOutput("Auto/Builder/" + autoName + "/Error", "Empty sequence");
            return Commands.none().withName(autoName + "_Empty");
        }

        Command auto = new SequentialCommandGroup(
                commandSequence.toArray(new Command[0])).withName(autoName);

        Logger.recordOutput("Auto/Builder/" + autoName + "/Built", true);
        return auto;
    }

    /**
     * Builds and registers the auto for dashboard selection.
     */
    public Command buildAndRegister() {
        Command auto = build();
        registerAuto(autoName, auto);
        return auto;
    }

    /**
     * Registers example autonomous routines.
     */
    public static void registerExampleAutos() {
        Logger.recordOutput("Auto/Builder/Status", "Registering Example Autos...");

        // Simple neutral zone auto using builder
        new NemesisAutoBuilder("SimpleNeutral")
                .startWith(PathManager.pathfindToNeutralZone())
                .thenWait(2.0)
                .thenPath(PathManager.pathfindToHub())
                .buildAndRegister();

        // Fuel Test Auto (static sequence of movements to neutral zone locations and hub)
        // This auto demonstrates driving to multiple fixed points on the field.
        new NemesisAutoBuilder("Fuel Test Auto")
                .startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(PathManager.NEUTRAL_CENTER))) // Start at center
                .thenWait(0.5)
                .thenPathfindTo(PathManager.NEUTRAL_LEFT) // Drive to left neutral
                .thenWait(1.0) // Simulate intaking
                .thenPathfindTo(PathManager.NEUTRAL_RIGHT) // Drive to right neutral
                .thenWait(1.0) // Simulate intaking
                .thenPathfindTo(PathManager.NEUTRAL_CENTER) // Drive back to center
                .thenWait(0.5)
                .thenPathfindTo(PathManager.BLUE_HUB) // Drive to hub to score
                .thenWait(1.0) // Simulate scoring
                .buildAndRegister();


        AutoConfig.loadAllPaths();

        Optional<AutoConfig.ChoreoTrajectory> choreoPathTest = AutoConfig.getPath("NewPath");
        NemesisAutoBuilder choreoAutoTest = new NemesisAutoBuilder("Choreo Path Auto");

        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartATrench = AutoConfig.getPath("StartATrench");
        NemesisAutoBuilder choreoAutoStartATrench = new NemesisAutoBuilder("Start A Trench");

        // Logic for choreoPathTest (NewPath)
        if (choreoPathTest.isPresent()) {
            Logger.recordOutput("Auto/Choreo/NewPathPresent", true);
            List<AutoConfig.TrajectorySample> samples = choreoPathTest.get().getSamples();
            if (!samples.isEmpty()) {
                choreoAutoTest.startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(samples.get(0).getPose())));
                for (int i = 1; i < samples.size(); i++) {
                    AutoConfig.TrajectorySample sample = samples.get(i);
                    Command driveToNextWaypoint = PathManager.pathfindToPose(sample.getPose());

                    // EXAMPLE: Run a command IN PARALLEL with a path segment.
                    // Here, we run the intake while driving to the waypoint at index 3.
                    // The `thenDeadline` group will end as soon as the drive command finishes.
                    if (i == 2) {
                        // Replace this with your desired parallel command.
                        // This command runs the intake at 6.0V and requires the Intake subsystem.
                        // It will be interrupted by the deadline (the drive command).
                        Command runIntakeCommand = Commands.run(
                                () -> RobotState.getIntake().intakeIO0.setVoltage(1.0),
                                RobotState.getIntake());
                        choreoAutoTest.thenDeadline(driveToNextWaypoint, runIntakeCommand);
                    } else {
                        // For all other waypoints, just drive there sequentially.
                        choreoAutoTest.thenAction(driveToNextWaypoint);
                    }
                }
            } else {
                Logger.recordOutput("Auto/Choreo/NewPath/EmptySamples", true);
            }
        } else {
            Logger.recordOutput("Auto/Choreo/NewPathNotFound", true);
        }

        // Logic for choreoPathStartATrench (Start A Trench)
        if (choreoPathStartATrench.isPresent()) {
            List<AutoConfig.TrajectorySample> samples = choreoPathStartATrench.get().getSamples();
            Logger.recordOutput("Auto/Choreo/StartATrench/SamplesSize", samples.size());
            if (!samples.isEmpty()) {
                choreoAutoStartATrench.startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(samples.get(0).getPose())));
                Logger.recordOutput("Auto/Choreo/StartATrench/FirstCommandAdded", true);
                for (int i = 1; i < samples.size(); i++) {
                    AutoConfig.TrajectorySample sample = samples.get(i);
                    Command driveToNextWaypoint = PathManager.pathfindToPose(sample.getPose());
                    if (i == 1) {
                        Command aim = new Aim(RobotState.getShootWhileMoveOutputs());
                        Command shoot = Commands.run(
                            () -> RobotState.getFlywheel().runFlywheelRPM(RobotState.getShootWhileMoveOutputs().flywheelRPM),
                            RobotState.getFlywheel());
                        Command aimAndShoot = new ParallelCommandGroup(aim, shoot);
                        choreoAutoStartATrench.thenDeadline(driveToNextWaypoint, aimAndShoot);
                    } else if (i == 3) {
                        Command dropIntake = Commands.run(
                            () -> RobotState.getIntakeArm().setPosition0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                            RobotState.getIntakeArm());
                        choreoAutoStartATrench.thenDeadline(driveToNextWaypoint, dropIntake);
                    } else if (i == 4) {
                        Command dropIntake = Commands.run(
                            () -> RobotState.getIntakeArm().setPosition0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                            RobotState.getIntakeArm());
                        Command runIntake = Commands.run(
                            () -> RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE),
                            RobotState.getIntake());
                        Command dropAndRunIntake = new ParallelCommandGroup(dropIntake, runIntake);
                        choreoAutoStartATrench.thenDeadline(driveToNextWaypoint, dropAndRunIntake);
                    } else if (i == 5) {
                        Command raiseIntake = Commands.run(
                            () -> RobotState.getIntakeArm().setPosition0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS),
                            RobotState.getIntakeArm());
                        choreoAutoStartATrench.thenDeadline(driveToNextWaypoint, raiseIntake);
                    } else if (i == 7) {
                        Command aim = new Aim(RobotState.getShootWhileMoveOutputs());
                        Command shoot = Commands.run(
                            () -> RobotState.getFlywheel().runFlywheelRPM(RobotState.getShootWhileMoveOutputs().flywheelRPM),
                            RobotState.getFlywheel());
                        Command aimAndShoot = new ParallelCommandGroup(aim, shoot);
                        choreoAutoStartATrench.thenDeadline(driveToNextWaypoint, aimAndShoot);
                    } else if (i == 8) {
                        // CLIMB SEQUENCE
                    } else {
                        choreoAutoStartATrench.thenAction(driveToNextWaypoint);
                    }
                }
            } else {
                Logger.recordOutput("Auto/Choreo/StartATrench/EmptySamples", true);
            }
        } else {
            Logger.recordOutput("Auto/Choreo/StartATrenchNotFound", true);
        }

        choreoAutoTest.buildAndRegister();
        choreoAutoStartATrench.buildAndRegister();

        Logger.recordOutput("Auto/Builder/TotalRegistered", autoRegistry.size());
        Logger.recordOutput("Auto/ExampleAutos/Registered", true);
    }
}
