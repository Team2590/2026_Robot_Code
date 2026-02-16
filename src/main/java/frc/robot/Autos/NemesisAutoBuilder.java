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
        AutoConfig.configureAutoBuilder();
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
        Optional<Command> choreoNewPath = Optional.empty();
        if (choreoPathTest.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathTest.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/NewPath/SamplesSize", samples.size());
            if (samples.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();
                int i = 2;
                double startTime = (waypointTimes.size() > i - 1)
                        ? waypointTimes.get(i - 1)
                        : samples.get(i - 1).timestamp;
                double endTime = (waypointTimes.size() > i)
                        ? waypointTimes.get(i)
                        : samples.get(i).timestamp;
                Command runIntakeCommand = Commands.run(
                        () -> RobotState.getIntake().intakeIO0.setVoltage(1.0),
                        RobotState.getIntake());
                timedActions.add(new AutoConfig.TimedAction(startTime, endTime, runIntakeCommand));
                choreoNewPath = AutoConfig.buildChoreoAutoWithTimedActions("NewPath", timedActions);
            }
        }
        if (choreoNewPath.isEmpty()) {
            choreoNewPath = AutoConfig.buildChoreoAuto("NewPath");
        }

        if (choreoNewPath.isPresent()) {
            new NemesisAutoBuilder("Choreo Path Auto")
                    .startWith(choreoNewPath.get())
                    .buildAndRegister();
        } else {
            Logger.recordOutput("Auto/Choreo/NewPathNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartATrench = AutoConfig.getPath("StartATrench");
        Optional<Command> choreoStartATrench = Optional.empty();
        if (choreoPathStartATrench.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartATrench.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartATrench/SamplesSize", samples.size());
            if (samples.size() >= 8) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                int i1 = 1;
                double t1Start = (waypointTimes.size() > i1 - 1)
                        ? waypointTimes.get(i1 - 1)
                        : samples.get(i1 - 1).timestamp;
                double t1End = (waypointTimes.size() > i1)
                        ? waypointTimes.get(i1)
                        : samples.get(i1).timestamp;
                Command aimAndShoot1 = new Aim();
                timedActions.add(new AutoConfig.TimedAction(t1Start, t1End, aimAndShoot1));

                int i3 = 3;
                double t3Start = (waypointTimes.size() > i3 - 1)
                        ? waypointTimes.get(i3 - 1)
                        : samples.get(i3 - 1).timestamp;
                double t3End = (waypointTimes.size() > i3)
                        ? waypointTimes.get(i3)
                        : samples.get(i3).timestamp;
                Command dropIntake = Commands.run(
                        () -> RobotState.getIntakeArm().setPosition0(
                                SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                        RobotState.getIntakeArm());
                timedActions.add(new AutoConfig.TimedAction(t3Start, t3End, dropIntake));

                int i4 = 4;
                double t4Start = (waypointTimes.size() > i4 - 1)
                        ? waypointTimes.get(i4 - 1)
                        : samples.get(i4 - 1).timestamp;
                double t4End = (waypointTimes.size() > i4)
                        ? waypointTimes.get(i4)
                        : samples.get(i4).timestamp;
                Command dropAndRunIntake = new ParallelCommandGroup(
                        Commands.run(
                                () -> RobotState.getIntakeArm().setPosition0(
                                        SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                                RobotState.getIntakeArm()),
                        Commands.run(
                                () -> RobotState.getIntake().runIntake0Voltage(
                                        SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE),
                                RobotState.getIntake()));
                timedActions.add(new AutoConfig.TimedAction(t4Start, t4End, dropAndRunIntake));

                int i5 = 5;
                double t5Start = (waypointTimes.size() > i5 - 1)
                        ? waypointTimes.get(i5 - 1)
                        : samples.get(i5 - 1).timestamp;
                double t5End = (waypointTimes.size() > i5)
                        ? waypointTimes.get(i5)
                        : samples.get(i5).timestamp;
                Command raiseIntake = Commands.run(
                        () -> RobotState.getIntakeArm().setPosition0(
                                SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS),
                        RobotState.getIntakeArm());
                timedActions.add(new AutoConfig.TimedAction(t5Start, t5End, raiseIntake));

                int i7 = 7;
                double t7Start = (waypointTimes.size() > i7 - 1)
                        ? waypointTimes.get(i7 - 1)
                        : samples.get(i7 - 1).timestamp;
                double t7End = (waypointTimes.size() > i7)
                        ? waypointTimes.get(i7)
                        : samples.get(i7).timestamp;
                Command aimAndShoot7 = new Aim();
                timedActions.add(new AutoConfig.TimedAction(t7Start, t7End, aimAndShoot7));

                choreoStartATrench = AutoConfig.buildChoreoAutoWithTimedActions("StartATrench", timedActions);
            }
        }
        if (choreoStartATrench.isEmpty()) {
            choreoStartATrench = AutoConfig.buildChoreoAuto("StartATrench");
        }

        if (choreoStartATrench.isPresent()) {
            new NemesisAutoBuilder("Start A Trench")
                    .startWith(choreoStartATrench.get())
                    .buildAndRegister();
        } else {
            Logger.recordOutput("Auto/Choreo/StartATrenchNotFound", true);
        }

        Logger.recordOutput("Auto/Builder/TotalRegistered", autoRegistry.size());
        Logger.recordOutput("Auto/ExampleAutos/Registered", true);
    }
}
