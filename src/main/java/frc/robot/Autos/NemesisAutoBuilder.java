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
import frc.robot.CommandFactories.IntakeFactory;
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

    private static Optional<AutoConfig.TimedAction> createTimedActionAtWaypoint(
        int waypointIndex,
        List<Double> waypointTimes,
        List<AutoConfig.TrajectorySample> samples,
        Command command) {
        
        if (samples.size() <= waypointIndex) {
            return Optional.empty();
        }
        
        double startTime = (waypointTimes.size() > waypointIndex - 1)
            ? waypointTimes.get(waypointIndex - 1)
            : samples.get(waypointIndex - 1).timestamp;
        double endTime = (waypointTimes.size() > waypointIndex)
            ? waypointTimes.get(waypointIndex)
            : samples.get(waypointIndex).timestamp;
        
        return Optional.of(new AutoConfig.TimedAction(startTime, endTime, command));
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

                Command aimAndShoot1 = new Aim();
                createTimedActionAtWaypoint(1, waypointTimes, samples, aimAndShoot1)
                    .ifPresent(timedActions::add);

                Command dropIntake = IntakeFactory.deployIntake0AndStow1();
                createTimedActionAtWaypoint(3, waypointTimes, samples, dropIntake)
                    .ifPresent(timedActions::add);

                Command dropAndRunIntake = IntakeFactory.runIntake0();
                createTimedActionAtWaypoint(4, waypointTimes, samples, dropAndRunIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntake = IntakeFactory.setIntake0HomePos();
                createTimedActionAtWaypoint(5, waypointTimes, samples, raiseIntake)
                    .ifPresent(timedActions::add);

                Command aimAndShoot7 = new Aim();
                createTimedActionAtWaypoint(7, waypointTimes, samples, aimAndShoot7)
                    .ifPresent(timedActions::add);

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
        
        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartABump = AutoConfig.getPath("StartABump");
        Optional<Command> choreoStartABump = Optional.empty();
        if (choreoPathStartABump.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartABump.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartABump/SamplesSize", samples.size());
            if (samples.size() >= 10) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command aimAndShootAndDropIntake = new ParallelCommandGroup(new Aim(), IntakeFactory.runIntake0());
                createTimedActionAtWaypoint(2, waypointTimes, samples, aimAndShootAndDropIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntakeAndShoot = new ParallelCommandGroup(new Aim(), IntakeFactory.setIntake0HomePos());
                createTimedActionAtWaypoint(3, waypointTimes, samples, raiseIntakeAndShoot)
                    .ifPresent(timedActions::add);

                Command dropAndRunIntake = IntakeFactory.runIntake0();
                createTimedActionAtWaypoint(6, waypointTimes, samples, dropAndRunIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntake = IntakeFactory.setIntake0HomePos();
                createTimedActionAtWaypoint(7, waypointTimes, samples, raiseIntake)
                    .ifPresent(timedActions::add);

                Command aimAndShoot = new Aim();
                createTimedActionAtWaypoint(9, waypointTimes, samples, aimAndShoot)
                    .ifPresent(timedActions::add);

                choreoStartABump = AutoConfig.buildChoreoAutoWithTimedActions("StartABump", timedActions);
            }
        }
        if (choreoStartABump.isEmpty()) {
            choreoStartABump = AutoConfig.buildChoreoAuto("StartABump");
        }

        if (choreoStartABump.isPresent()) {
            new NemesisAutoBuilder("Start A Bump")
                    .startWith(choreoStartABump.get())
                    .buildAndRegister();
        } else {
            Logger.recordOutput("Auto/Choreo/StartABumpNotFound", true);
        }



        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartCTrench = AutoConfig.getPath("StartCTrench");
        Optional<Command> choreoStartCTrench = Optional.empty();
        if (choreoPathStartCTrench.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartCTrench.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartCTrench/SamplesSize", samples.size());
            if (samples.size() >= 8) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command aimAndShoot1 = new Aim();
                createTimedActionAtWaypoint(1, waypointTimes, samples, aimAndShoot1)
                    .ifPresent(timedActions::add);

                Command dropIntake = IntakeFactory.deployIntake0AndStow1();
                createTimedActionAtWaypoint(3, waypointTimes, samples, dropIntake)
                    .ifPresent(timedActions::add);

                Command dropAndRunIntake = IntakeFactory.runIntake0();
                createTimedActionAtWaypoint(4, waypointTimes, samples, dropAndRunIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntake = IntakeFactory.setIntake0HomePos();
                createTimedActionAtWaypoint(5, waypointTimes, samples, raiseIntake)
                    .ifPresent(timedActions::add);

                Command aimAndShoot7 = new Aim();
                createTimedActionAtWaypoint(7, waypointTimes, samples, aimAndShoot7)
                    .ifPresent(timedActions::add);

                choreoStartCTrench = AutoConfig.buildChoreoAutoWithTimedActions("StartCTrench", timedActions);
            }
        }
        if (choreoStartCTrench.isEmpty()) {
            choreoStartCTrench = AutoConfig.buildChoreoAuto("StartCTrench");
        }

        if (choreoStartCTrench.isPresent()) {
            new NemesisAutoBuilder("Start C Trench")
                    .startWith(choreoStartCTrench.get())
                    .buildAndRegister();
        } else {
            Logger.recordOutput("Auto/Choreo/StartCTrenchNotFound", true);
        }

        Logger.recordOutput("Auto/Builder/TotalRegistered", autoRegistry.size());
        Logger.recordOutput("Auto/ExampleAutos/Registered", true);
    }{
    // --- THE DYNAMIC VISION AUTO ---
        new NemesisAutoBuilder("Vision Hunter")
            // 1. Drive to where the camera sees a piece (or fallback to center)
            .startWith(PathManager.pathfindToVisibleObject())
            
            // 2. Intake the piece while moving
            .thenDeadline(
                Commands.waitSeconds(1.5), 
                IntakeFactory.runIntake0()
            )
            
            // 3. Automatically pathfind back to the scoring Hub
            .thenPathfindTo(PathManager.BLUE_HUB)
            
            // 4. Fire!
            .thenAction(new Aim())
            .buildAndRegister();
}
}
