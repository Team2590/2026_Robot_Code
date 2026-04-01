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
import frc.robot.commands.HoodCharacterization;
import frc.robot.commands.IntakeJiggle;
import frc.robot.commands.Shoot;

import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

public class NemesisAutoBuilder {

    private static final Map<String, Command> autoRegistry = new HashMap<>();
    private static final Map<String, String> autoPathRegistry = new HashMap<>();

    private static SendableChooser<Command> autoChooser;

    private final String autoName;

    private final List<Command> commandSequence = new ArrayList<>();

    public static void initialize() {
        Logger.recordOutput("Auto/Builder/Status", "Initializing...");
        AutoConfig.configureAutoBuilder();
        PathManager.initialize();

        autoChooser = new SendableChooser<>();
        autoChooser.setDefaultOption("None", Commands.none());
        autoChooser.addOption("Hood FF Characterization", new HoodCharacterization(RobotState.getHood(), RobotState.getHood()::setVoltage, RobotState.getHood()::getCharacterizationVelocity));
        autoChooser.addOption("IntakeArm FF Characterization", new HoodCharacterization(RobotState.getIntakeArm(), RobotState.getIntakeArm()::setVoltage, RobotState.getIntakeArm()::getCharacterizationVelocity));
        autoChooser.addOption("Turret FF Characterization", new HoodCharacterization(RobotState.getTurret(), RobotState.getTurret()::setVoltage, RobotState.getTurret()::getCharacterizationVelocity));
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

    public static void registerAutoPath(String autoName, String pathName) {
        autoPathRegistry.put(autoName, pathName);
    }

    public static Optional<String> getSelectedAutoName() {
        if (autoChooser == null) {
            return Optional.empty();
        }
        Command selected = autoChooser.getSelected();
        if (selected == null) {
            return Optional.empty();
        }
        for (Map.Entry<String, Command> entry : autoRegistry.entrySet()) {
            if (entry.getValue() == selected) {
                return Optional.of(entry.getKey());
            }
        }
        return Optional.empty();
    }

    public static Optional<Pose2d> getStartPoseForAutoName(String autoName) {
        String pathName = autoPathRegistry.get(autoName);
        if (pathName == null) {
            return Optional.empty();
        }
        Optional<AutoConfig.ChoreoTrajectory> trajectory = AutoConfig.getPath(pathName);
        if (trajectory.isEmpty()) {
            return Optional.empty();
        }
        List<AutoConfig.TrajectorySample> samples = trajectory.get().getSamples();
        if (samples.isEmpty()) {
            return Optional.empty();
        }
        AutoConfig.TrajectorySample firstSample = samples.get(0);
        Pose2d startPose = AutoConfig.shouldMirrorPaths()
                ? firstSample.mirror().getPose()
                : firstSample.getPose();
        return Optional.of(startPose);
    }

    public static Optional<Pose2d> getSelectedAutoStartPose() {
        return getSelectedAutoName().flatMap(NemesisAutoBuilder::getStartPoseForAutoName);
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

        // Fuel Test Auto (static sequence of movements to neutral zone locations and
        // hub)
        // This auto demonstrates driving to multiple fixed points on the field.
        new NemesisAutoBuilder("Fuel Test Auto")
                .startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(PathManager.NEUTRAL_CENTER))) // Start
                                                                                                              // at
                                                                                                              // center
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
                        () -> RobotState.getIntake().intakeIO.setVoltage(1.0),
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
            if (waypointTimes.size() >= 4) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command dropIntake = IntakeFactory.stowIntake();
                createTimedActionAtWaypoint(3, waypointTimes, samples, dropIntake)
                    .ifPresent(timedActions::add);

                Command dropAndRunIntake = IntakeFactory.runIntake();
                createTimedActionAtWaypoint(4, waypointTimes, samples, dropAndRunIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntake = IntakeFactory.setIntakeHomePos();
                createTimedActionAtWaypoint(5, waypointTimes, samples, raiseIntake)
                    .ifPresent(timedActions::add);

                // Aiming and flywheel/hood control are handled continuously by default commands.

                choreoStartATrench = AutoConfig.buildChoreoAutoWithTimedActions("StartATrench", timedActions);
            }
        }
        if (choreoStartATrench.isEmpty()) {
            choreoStartATrench = AutoConfig.buildChoreoAuto("StartATrench");
        }

        // if (choreoStartATrench.isPresent()) {
        //     Command postPathActions = Commands.parallel(
        //             Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
        //             new frc.robot.commands.Shoot(),
        //             new frc.robot.commands.IntakeJiggle(),
        //             RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
        //     new NemesisAutoBuilder("Start A Trench")
        //             .startWith(choreoStartATrench.get())
        //             .thenAction(postPathActions)
        //             .buildAndRegister();
        //     registerAutoPath("Start A Trench", "StartATrench");
        // } else {
        //     Logger.recordOutput("Auto/Choreo/StartATrenchNotFound", true);
        // }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartATrenchReturn = AutoConfig.getPath("StartATrenchReturn");
        Optional<Command> choreoStartATrenchReturn = Optional.empty();
        if (choreoPathStartATrenchReturn.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartATrenchReturn.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartATrenchReturn/SamplesSize", samples.size());
            if (waypointTimes.size() >= 15) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntake1 = Commands.parallel(
                        IntakeFactory.deployIntake(),
                        RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart1 = waypointTimes.get(2);
                double intakeEnd1 = waypointTimes.get(10);
                timedActions.add(new AutoConfig.TimedAction(intakeStart1, intakeEnd1, deployAndRunIntake1));

                Command retractIntake = IntakeFactory.setIntakeHomePos();
                double retractStart = waypointTimes.get(10);
                double retractEnd = waypointTimes.get(14);
                timedActions.add(new AutoConfig.TimedAction(retractStart, retractEnd, retractIntake));

                Command deployAndRunIntake2 = Commands.parallel(
                        IntakeFactory.deployIntake(),
                        RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart2 = waypointTimes.get(14);
                double intakeEnd2 = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(intakeStart2, intakeEnd2, deployAndRunIntake2));

                // Aiming and flywheel/hood control are handled continuously by default commands.

                choreoStartATrenchReturn = AutoConfig.buildChoreoAutoWithTimedActions("StartATrenchReturn", timedActions);
            }
        }
        if (choreoStartATrenchReturn.isEmpty()) {
            choreoStartATrenchReturn = AutoConfig.buildChoreoAuto("StartATrenchReturn");
        }

        if (choreoStartATrenchReturn.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Start A Trench Return")
                    .startWith(choreoStartATrenchReturn.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Start A Trench Return", "StartATrenchReturn");
        } else {
            Logger.recordOutput("Auto/Choreo/StartATrenchReturnNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathLeftBump = AutoConfig.getPath("LeftBump");
        Optional<Command> choreoLeftBump = Optional.empty();
        if (choreoPathLeftBump.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathLeftBump.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/LeftBump/SamplesSize", samples.size());
            if (samples.size() >= 2) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntake = Commands.parallel(
                        IntakeFactory.deployIntake(),
                        RobotState.getIntake().runIntakeVoltage(
                                SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart = 0.0;
                double intakeEnd = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(intakeStart, intakeEnd, deployAndRunIntake));

                choreoLeftBump = AutoConfig.buildChoreoAutoWithTimedActions("LeftBump", timedActions);
            }
        }
        if (choreoLeftBump.isEmpty()) {
            choreoLeftBump = AutoConfig.buildChoreoAuto("LeftBump");
        }

        if (choreoLeftBump.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Left Bump")
                    .startWith(choreoLeftBump.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Left Bump", "LeftBump");
        } else {
            Logger.recordOutput("Auto/Choreo/LeftBumpNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartCTrench = AutoConfig.getPath("StartCTrench");
        Optional<Command> choreoStartCTrench = Optional.empty();
        if (choreoPathStartCTrench.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartCTrench.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartCTrench/SamplesSize", samples.size());
            if (waypointTimes.size() >= 4) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command dropIntake = IntakeFactory.stowIntake();
                createTimedActionAtWaypoint(3, waypointTimes, samples, dropIntake)
                    .ifPresent(timedActions::add);

                Command dropAndRunIntake = IntakeFactory.runIntake();
                createTimedActionAtWaypoint(4, waypointTimes, samples, dropAndRunIntake)
                    .ifPresent(timedActions::add);

                Command raiseIntake = IntakeFactory.setIntakeHomePos();
                createTimedActionAtWaypoint(5, waypointTimes, samples, raiseIntake)
                    .ifPresent(timedActions::add);

                // Aiming and flywheel/hood control are handled continuously by default commands.

                choreoStartCTrench = AutoConfig.buildChoreoAutoWithTimedActions("StartCTrench", timedActions);
            }
        }
        if (choreoStartCTrench.isEmpty()) {
            choreoStartCTrench = AutoConfig.buildChoreoAuto("StartCTrench");
        }

        if (choreoStartCTrench.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Start C Trench")
                    .startWith(choreoStartCTrench.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Start C Trench", "StartCTrench");
        } else {
            Logger.recordOutput("Auto/Choreo/StartCTrenchNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartCTrenchReturn = AutoConfig.getPath("StartCTrenchReturn");
        Optional<Command> choreoStartCTrenchReturn = Optional.empty();
        if (choreoPathStartCTrenchReturn.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartCTrenchReturn.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartCTrenchReturn/SamplesSize", samples.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntake = Commands.parallel(
                        IntakeFactory.deployIntake(),
                        RobotState.getIntake()
                                .runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart = waypointTimes.get(2);
                double intakeEnd = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(intakeStart, intakeEnd, deployAndRunIntake));

                choreoStartCTrenchReturn = AutoConfig.buildChoreoAutoWithTimedActions(
                        "StartCTrenchReturn",
                        timedActions);
            }
        }
        if (choreoStartCTrenchReturn.isEmpty()) {
            choreoStartCTrenchReturn = AutoConfig.buildChoreoAuto("StartCTrenchReturn");
        }

        if (choreoStartCTrenchReturn.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Start C Trench Return")
                    .startWith(choreoStartCTrenchReturn.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Start C Trench Return", "StartCTrenchReturn");
        } else {
            Logger.recordOutput("Auto/Choreo/StartCTrenchReturnNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathAlleyOOPTrenchA = AutoConfig.getPath("AlleyOOPTrenchA");
        Optional<Command> choreoAlleyOOPTrenchA = Optional.empty();
        if (choreoPathAlleyOOPTrenchA.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathAlleyOOPTrenchA.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/AlleyOOPTrenchA/SamplesSize", samples.size());
            if (waypointTimes.size() >= 23) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployIntake = IntakeFactory.deployIntake0AndStow1();
                double deployStart = waypointTimes.get(3);
                double deployEnd = waypointTimes.get(4);
                timedActions.add(new AutoConfig.TimedAction(deployStart, deployEnd, deployIntake));

                Command runIntake = RobotState.getIntake().runIntake0Voltage(
                        SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE);
                double runIntakeStart = waypointTimes.get(4);
                double runIntakeEnd = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(runIntakeStart, runIntakeEnd, runIntake));

                Command passing = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.PASSING_DEPOT)),
                        Commands.run(
                                () -> RobotState.getHood().setPositionDegrees(
                                        RobotState.getShootWhileMoveOutputs().hoodPositionDegrees),
                                RobotState.getHood()),
                        Commands.run(
                                () -> RobotState.getSpindexer().getIO()
                                        .setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE),
                                RobotState.getSpindexer()),
                        Commands.run(
                                () -> RobotState.getFeeder().getIO()
                                        .setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
                                RobotState.getFeeder()));
                double passingStart = waypointTimes.get(6);
                double passingEnd = waypointTimes.get(16);
                timedActions.add(new AutoConfig.TimedAction(passingStart, passingEnd, passing));

                Command shootHub = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot());
                double shootHubStart = waypointTimes.get(16);
                double shootHubEnd = 30.0;
                timedActions.add(new AutoConfig.TimedAction(shootHubStart, shootHubEnd, shootHub));

                Command intakeJiggle = new IntakeJiggle();
                double jiggleStart = waypointTimes.get(22);
                double jiggleEnd = 30.0;
                timedActions.add(new AutoConfig.TimedAction(jiggleStart, jiggleEnd, intakeJiggle));

                choreoAlleyOOPTrenchA = AutoConfig.buildChoreoAutoWithTimedActions("AlleyOOPTrenchA", timedActions);
            }
        }
        if (choreoAlleyOOPTrenchA.isEmpty()) {
            choreoAlleyOOPTrenchA = AutoConfig.buildChoreoAuto("AlleyOOPTrenchA");
        }

        if (choreoAlleyOOPTrenchA.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("AlleyOOP Trench A")
                    .startWith(choreoAlleyOOPTrenchA.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("AlleyOOP Trench A", "AlleyOOPTrenchA");
        } else {
            Logger.recordOutput("Auto/Choreo/AlleyOOPTrenchANotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathAlleyOOPTrenchC = AutoConfig.getPath("AlleyOOPTrenchC");
        Optional<Command> choreoAlleyOOPTrenchC = Optional.empty();
        if (choreoPathAlleyOOPTrenchC.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathAlleyOOPTrenchC.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/AlleyOOPTrenchC/SamplesSize", samples.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployIntakeC = IntakeFactory.deployIntake0AndStow1();
                double deployStartC = waypointTimes.get(3);
                double deployEndC = waypointTimes.get(4);
                timedActions.add(new AutoConfig.TimedAction(deployStartC, deployEndC, deployIntakeC));

                Command runIntakeC = RobotState.getIntake().runIntake0Voltage(
                        SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE);
                double runIntakeStartC = waypointTimes.get(4);
                double runIntakeEndC = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(runIntakeStartC, runIntakeEndC, runIntakeC));

                Command passingC = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.PASSING_OUTPOST)),
                        Commands.run(
                                () -> RobotState.getHood().setPositionDegrees(
                                        RobotState.getShootWhileMoveOutputs().hoodPositionDegrees),
                                RobotState.getHood()),
                        Commands.run(
                                () -> RobotState.getSpindexer().getIO()
                                        .setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE),
                                RobotState.getSpindexer()),
                        Commands.run(
                                () -> RobotState.getFeeder().getIO()
                                        .setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
                                RobotState.getFeeder()));
                double passingStartC = waypointTimes.get(6);
                double passingEndC = waypointTimes.get(16);
                timedActions.add(new AutoConfig.TimedAction(passingStartC, passingEndC, passingC));

                Command shootHubC = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot());
                double shootHubStartC = waypointTimes.get(16);
                double shootHubEndC = 30.0;
                timedActions.add(new AutoConfig.TimedAction(shootHubStartC, shootHubEndC, shootHubC));

                Command intakeJiggleC = new IntakeJiggle();
                double jiggleStartC = waypointTimes.get(22);
                double jiggleEndC = 30.0;
                timedActions.add(new AutoConfig.TimedAction(jiggleStartC, jiggleEndC, intakeJiggleC));

                choreoAlleyOOPTrenchC = AutoConfig.buildChoreoAutoWithTimedActions("AlleyOOPTrenchC", timedActions);
            }
        }
        if (choreoAlleyOOPTrenchC.isEmpty()) {
            choreoAlleyOOPTrenchC = AutoConfig.buildChoreoAuto("AlleyOOPTrenchC");
        }

        if (choreoAlleyOOPTrenchC.isPresent()) {
            Command postPathActionsC = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("AlleyOOP Trench C")
                    .startWith(choreoAlleyOOPTrenchC.get())
                    .thenAction(postPathActionsC)
                    .buildAndRegister();
            registerAutoPath("AlleyOOP Trench C", "AlleyOOPTrenchC");
        } else {
            Logger.recordOutput("Auto/Choreo/AlleyOOPTrenchCNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathSingleSwipeA = AutoConfig.getPath("SingleSwipeTrenchA");
        Optional<Command> choreoSingleSwipeA = Optional.empty();
        if (choreoPathSingleSwipeA.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathSingleSwipeA.get();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/SingleSwipeTrenchA/WaypointCount", waypointTimes.size());
            if (waypointTimes.size() >= 7) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntakeSA = Commands.parallel(
                        IntakeFactory.deployIntake0AndStow1(),
                        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(2), trajectory.getTotalTime(), deployAndRunIntakeSA));

                Command shootAndJiggleSA = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(6), 30.0, shootAndJiggleSA));

                choreoSingleSwipeA = AutoConfig.buildChoreoAutoWithTimedActions("SingleSwipeTrenchA", timedActions);
            }
        }
        if (choreoSingleSwipeA.isEmpty()) {
            choreoSingleSwipeA = AutoConfig.buildChoreoAuto("SingleSwipeTrenchA");
        }
        if (choreoSingleSwipeA.isPresent()) {
            Command postSA = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("SingleSwipe Trench A")
                    .startWith(choreoSingleSwipeA.get())
                    .thenAction(postSA)
                    .buildAndRegister();
            registerAutoPath("SingleSwipe Trench A", "SingleSwipeTrenchA");
        } else {
            Logger.recordOutput("Auto/Choreo/SingleSwipeTrenchANotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathSingleSwipeC = AutoConfig.getPath("SingleSwipeTrenchC");
        Optional<Command> choreoSingleSwipeC = Optional.empty();
        if (choreoPathSingleSwipeC.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathSingleSwipeC.get();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/SingleSwipeTrenchC/WaypointCount", waypointTimes.size());
            if (waypointTimes.size() >= 7) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntakeSC = Commands.parallel(
                        IntakeFactory.deployIntake0AndStow1(),
                        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(2), trajectory.getTotalTime(), deployAndRunIntakeSC));

                Command shootAndJiggleSC = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(6), 30.0, shootAndJiggleSC));

                choreoSingleSwipeC = AutoConfig.buildChoreoAutoWithTimedActions("SingleSwipeTrenchC", timedActions);
            }
        }
        if (choreoSingleSwipeC.isEmpty()) {
            choreoSingleSwipeC = AutoConfig.buildChoreoAuto("SingleSwipeTrenchC");
        }
        if (choreoSingleSwipeC.isPresent()) {
            Command postSC = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("SingleSwipe Trench C")
                    .startWith(choreoSingleSwipeC.get())
                    .thenAction(postSC)
                    .buildAndRegister();
            registerAutoPath("SingleSwipe Trench C", "SingleSwipeTrenchC");
        } else {
            Logger.recordOutput("Auto/Choreo/SingleSwipeTrenchCNotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathDoubleSwipeA = AutoConfig.getPath("DoubleSwipeTrenchA");
        Optional<Command> choreoDoubleSwipeA = Optional.empty();
        if (choreoPathDoubleSwipeA.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathDoubleSwipeA.get();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/DoubleSwipeTrenchA/WaypointCount", waypointTimes.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntakeDA = Commands.parallel(
                        IntakeFactory.deployIntake0AndStow1(),
                        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                timedActions.add(new AutoConfig.TimedAction(0, trajectory.getTotalTime(), deployAndRunIntakeDA));

                Command shootHubDA = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(6), waypointTimes.get(7), shootHubDA));

                Command shootAndJiggleDA = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(12), 30.0, shootAndJiggleDA));

                choreoDoubleSwipeA = AutoConfig.buildChoreoAutoWithTimedActions("DoubleSwipeTrenchA", timedActions);
            }
        }
        if (choreoDoubleSwipeA.isEmpty()) {
            choreoDoubleSwipeA = AutoConfig.buildChoreoAuto("DoubleSwipeTrenchA");
        }
        if (choreoDoubleSwipeA.isPresent()) {
            Command postDA = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("DoubleSwipe Trench A")
                    .startWith(choreoDoubleSwipeA.get())
                    .thenAction(postDA)
                    .buildAndRegister();
            registerAutoPath("DoubleSwipe Trench A", "DoubleSwipeTrenchA");
        } else {
            Logger.recordOutput("Auto/Choreo/DoubleSwipeTrenchANotFound", true);
        }

        Optional<AutoConfig.ChoreoTrajectory> choreoPathDoubleSwipeC = AutoConfig.getPath("DoubleSwipeTrenchC");
        Optional<Command> choreoDoubleSwipeC = Optional.empty();
        if (choreoPathDoubleSwipeC.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathDoubleSwipeC.get();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/DoubleSwipeTrenchC/WaypointCount", waypointTimes.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntakeDC = Commands.parallel(
                        Commands.run(() -> IntakeFactory.deployIntake0AndStow1()),
                        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                timedActions.add(new AutoConfig.TimedAction(0, trajectory.getTotalTime(), deployAndRunIntakeDC));

                Command shootHubDC = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(6), waypointTimes.get(7), shootHubDC));

                Command shootAndJiggleDC = Commands.parallel(
                        Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                        new Shoot(),
                        new IntakeJiggle());
                timedActions.add(new AutoConfig.TimedAction(waypointTimes.get(12), 30.0, shootAndJiggleDC));

                choreoDoubleSwipeC = AutoConfig.buildChoreoAutoWithTimedActions("DoubleSwipeTrenchC", timedActions);
            }
        }
        if (choreoDoubleSwipeC.isEmpty()) {
            choreoDoubleSwipeC = AutoConfig.buildChoreoAuto("DoubleSwipeTrenchC");
        }
        if (choreoDoubleSwipeC.isPresent()) {
            Command postDC = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new Shoot(),
                    new IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("DoubleSwipe Trench C")
                    .startWith(choreoDoubleSwipeC.get())
                    .thenAction(postDC)
                    .buildAndRegister();
            registerAutoPath("DoubleSwipe Trench C", "DoubleSwipeTrenchC");
        } else {
            Logger.recordOutput("Auto/Choreo/DoubleSwipeTrenchCNotFound", true);
        }
      // StartATrenchReturnBump — same commands as StartATrenchReturn
        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartATrenchReturnBump = AutoConfig.getPath("StartATrenchReturnBump");
        Optional<Command> choreoStartATrenchReturnBump = Optional.empty();
        if (choreoPathStartATrenchReturnBump.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartATrenchReturnBump.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartATrenchReturnBump/SamplesSize", samples.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntake = Commands.parallel(
                        IntakeFactory.deployIntake0AndStow1(),
                        RobotState.getIntake()
                                .runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart = waypointTimes.get(2);
                double intakeEnd = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(intakeStart, intakeEnd, deployAndRunIntake));

                choreoStartATrenchReturnBump = AutoConfig.buildChoreoAutoWithTimedActions(
                        "StartATrenchReturnBump",
                        timedActions);
            }
        }
        if (choreoStartATrenchReturnBump.isEmpty()) {
            choreoStartATrenchReturnBump = AutoConfig.buildChoreoAuto("StartATrenchReturnBump");
        }

        if (choreoStartATrenchReturnBump.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new frc.robot.commands.Shoot(),
                    new frc.robot.commands.IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Start A Trench Return Bump")
                    .startWith(choreoStartATrenchReturnBump.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Start A Trench Return Bump", "StartATrenchReturnBump");
        } else {
            Logger.recordOutput("Auto/Choreo/StartATrenchReturnBumpNotFound", true);
        }

        // StartCTrenchReturnBump — same commands as StartCTrenchReturn
        Optional<AutoConfig.ChoreoTrajectory> choreoPathStartCTrenchReturnBump = AutoConfig.getPath("StartCTrenchReturnBump");
        Optional<Command> choreoStartCTrenchReturnBump = Optional.empty();
        if (choreoPathStartCTrenchReturnBump.isPresent()) {
            AutoConfig.ChoreoTrajectory trajectory = choreoPathStartCTrenchReturnBump.get();
            List<AutoConfig.TrajectorySample> samples = trajectory.getSamples();
            List<Double> waypointTimes = trajectory.getWaypointTimes();
            Logger.recordOutput("Auto/Choreo/StartCTrenchReturnBump/SamplesSize", samples.size());
            if (waypointTimes.size() >= 3) {
                List<AutoConfig.TimedAction> timedActions = new ArrayList<>();

                Command deployAndRunIntake = Commands.parallel(
                        IntakeFactory.deployIntake0AndStow1(),
                        RobotState.getIntake()
                                .runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
                double intakeStart = waypointTimes.get(2);
                double intakeEnd = trajectory.getTotalTime();
                timedActions.add(new AutoConfig.TimedAction(intakeStart, intakeEnd, deployAndRunIntake));

                choreoStartCTrenchReturnBump = AutoConfig.buildChoreoAutoWithTimedActions(
                        "StartCTrenchReturnBump",
                        timedActions);
            }
        }
        if (choreoStartCTrenchReturnBump.isEmpty()) {
            choreoStartCTrenchReturnBump = AutoConfig.buildChoreoAuto("StartCTrenchReturnBump");
        }

        if (choreoStartCTrenchReturnBump.isPresent()) {
            Command postPathActions = Commands.parallel(
                    Commands.run(() -> RobotState.setShootTarget(RobotState.ShootTarget.SCORING_HUB)),
                    new frc.robot.commands.Shoot(),
                    new frc.robot.commands.IntakeJiggle(),
                    RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
            new NemesisAutoBuilder("Start C Trench Return Bump")
                    .startWith(choreoStartCTrenchReturnBump.get())
                    .thenAction(postPathActions)
                    .buildAndRegister();
            registerAutoPath("Start C Trench Return Bump", "StartCTrenchReturnBump");
        } else {
            Logger.recordOutput("Auto/Choreo/StartCTrenchReturnBumpNotFound", true);
        }

        Logger.recordOutput("Auto/Builder/TotalRegistered", autoRegistry.size());
        Logger.recordOutput("Auto/ExampleAutos/Registered", true);
    }
}