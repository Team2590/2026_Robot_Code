package frc.robot.Autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

public class NemesisAutoBuilder {

    public enum Strategy {
        SCORE,
        PASS,
        HYBRID
    }

    private static AutoExecutor sharedExecutor;

    private static AutoStateMachine stateMachine;

    private static final Map<String, Command> autoRegistry = new HashMap<>();

    private static SendableChooser<Command> autoChooser;

    private static SendableChooser<Strategy> strategyChooser;

    private static double autoStartTime = 0;

    private static int currentBallCount = 8;

    private final String autoName;

    private final List<Command> commandSequence = new ArrayList<>();

    private final AutoExecutor executor;

    public static void initialize() {
        Logger.recordOutput("Auto/Builder/Status", "Initializing...");
        PathManager.initialize();

        sharedExecutor = new AutoExecutor();
        stateMachine = new AutoStateMachine(
                () -> currentBallCount,
                NemesisAutoBuilder::getTimeRemaining);

        autoChooser = new SendableChooser<>();
        autoChooser.setDefaultOption("None", Commands.none());
        SmartDashboard.putData("Auto Chooser", autoChooser);

        strategyChooser = new SendableChooser<>();
        strategyChooser.setDefaultOption("Score", Strategy.SCORE);
        strategyChooser.addOption("Pass", Strategy.PASS);
        strategyChooser.addOption("Hybrid", Strategy.HYBRID);
        SmartDashboard.putData("Auto Strategy", strategyChooser);

        Logger.recordOutput("Auto/System/Initialized", true);
    }

    public static AutoExecutor getExecutor() {
        if (sharedExecutor == null) {
            sharedExecutor = new AutoExecutor();
        }
        return sharedExecutor;
    }

    public static AutoStateMachine getStateMachine() {
        if (stateMachine == null) {
            stateMachine = new AutoStateMachine();
        }
        return stateMachine;
    }

    public static Command getSelectedAuto() {
        if (autoChooser == null) {
            return Commands.none();
        }
        Command selected = autoChooser.getSelected();
        return selected != null ? selected : Commands.none();
    }

    public static Strategy getSelectedStrategy() {
        if (strategyChooser == null) {
            return Strategy.SCORE;
        }
        return strategyChooser.getSelected();
    }

    public static void registerAuto(String name, Command auto) {
        Logger.recordOutput("Auto/Builder/RegisteredAuto", name);
        autoRegistry.put(name, auto);
        if (autoChooser != null) {
            autoChooser.addOption(name, auto);
        }
    }

    public static void startAutoTimer() {
        autoStartTime = Timer.getFPGATimestamp();
        Logger.recordOutput("Auto/Timer/Started", true);
    }

    public static double getTimeRemaining() {
        double elapsed = Timer.getFPGATimestamp() - autoStartTime;
        return Math.max(0, AutoConfig.AUTO_DURATION_SECONDS - elapsed);
    }

    public static boolean hasTimeFor(double requiredSeconds) {
        return getTimeRemaining() > requiredSeconds;
    }

    public static boolean shouldClimb() {
        return getTimeRemaining() <= AutoConfig.CLIMB_TRANSITION_TIME;
    }

    public static Command createDynamicAuto(Strategy strategy) {
        return Commands.sequence(
                Commands.runOnce(() -> {
                    startAutoTimer();
                    stateMachine.reset();
                    Logger.recordOutput("Auto/Dynamic/Strategy", strategy.name());
                }),

                Commands.repeatingSequence(
                        Commands.runOnce(() -> stateMachine.update()),

                        Commands.defer(() -> getCommandForCurrentState(strategy),
                                Set.of(RobotState.getDrive())))
                        .until(NemesisAutoBuilder::shouldClimb),

                Commands.runOnce(() -> {
                    stateMachine.transitionTo(AutoStateMachine.State.CLIMBING);
                    Logger.recordOutput("Auto/Dynamic/ClimbTransition", true);
                }),

                PathManager.pathfindToClimb()
                        .withTimeout(getTimeRemaining())

        ).withName("DynamicAuto_" + strategy.name());
    }

    private static Command getCommandForCurrentState(Strategy strategy) {
        return switch (stateMachine.getCurrentState()) {
            case IDLE, TRANSITING -> getTransitCommand(strategy);
            case INTAKING -> getIntakeCommand();
            case SCORING -> getScoringCommand();
            case INTAKE_AND_SCORE -> getIntakeAndScoreCommand();
            case PASSING -> getPassingCommand();
            case CLIMBING -> PathManager.pathfindToClimb();
        };
    }

    private static Command getTransitCommand(Strategy strategy) {
        Pose2d currentPose = RobotState.getDrive().getPose();
        double timeRemaining = getTimeRemaining();

        Optional<TaskOptimizer.FuelTarget> optimalTarget = TaskOptimizer.getOptimalTarget(currentPose, currentBallCount,
                timeRemaining, strategy);

        if (optimalTarget.isPresent()) {
            TaskOptimizer.FuelTarget target = optimalTarget.get();
            Logger.recordOutput("Auto/Dynamic/TargetSelected", target.name());

            return Commands.sequence(
                    PathManager.pathfindToPose(target.pose()),
                    Commands.runOnce(() -> stateMachine.transitionTo(AutoStateMachine.State.INTAKING)));
        }

        return Commands.sequence(
                PathManager.pathfindToHub(),
                Commands.runOnce(() -> stateMachine.transitionTo(AutoStateMachine.State.SCORING)));
    }

    private static Command getIntakeCommand() {
        return Commands.sequence(
                // Placeholder: Run intake while driving through zone
                Commands.waitSeconds(2.0).withName("IntakingFuel"),
                Commands.runOnce(() -> {
                    currentBallCount = Math.min(8, currentBallCount + 3);
                    Logger.recordOutput("Auto/Dynamic/BallCount", currentBallCount);
                    stateMachine.transitionTo(AutoStateMachine.State.TRANSITING);
                }));
    }

    private static Command getScoringCommand() {
        return Commands.sequence(
                PathManager.pathfindToHub(),
                // Placeholder: Score all balls
                Commands.waitSeconds(1.5).withName("ScoringFuel"),
                Commands.runOnce(() -> {
                    Logger.recordOutput("Auto/Dynamic/Scored", currentBallCount);
                    currentBallCount = 0;
                    stateMachine.transitionTo(AutoStateMachine.State.TRANSITING);
                }));
    }

    private static Command getPassingCommand() {
        return Commands.sequence(
                PathManager.pathfindToDepot(),
                // Placeholder: Pass balls to alliance
                Commands.waitSeconds(1.0).withName("PassingFuel"),
                Commands.runOnce(() -> {
                    Logger.recordOutput("Auto/Dynamic/Passed", currentBallCount);
                    currentBallCount = 0;
                    stateMachine.transitionTo(AutoStateMachine.State.TRANSITING);
                }));
    }

    private static Command getIntakeAndScoreCommand() {
        return Commands.parallel(
                // Placeholder: Intake runs continuously during movement
                Commands.run(() -> {
                    Logger.recordOutput("Auto/Dynamic/IntakeActive", true);
                }).withTimeout(4.0).withName("ContinuousIntake"),

                // Placeholder: Scoring runs in parallel
                Commands.sequence(
                        Commands.waitSeconds(0.5).withName("SpinUp"),
                        Commands.run(() -> {
                            Logger.recordOutput("Auto/Dynamic/ShootingWhileMoving", true);
                        }).withTimeout(3.0).withName("ShootWhileMove")))
                .finallyDo(() -> {
                    currentBallCount = Math.max(0, currentBallCount - 2);
                    if (currentBallCount <= 1) {
                        stateMachine.transitionTo(AutoStateMachine.State.TRANSITING);
                    }
                    Logger.recordOutput("Auto/Dynamic/BallCount", currentBallCount);
                }).withName("IntakeAndScore");
    }

    public NemesisAutoBuilder(String autoName) {
        this.autoName = autoName;
        this.executor = getExecutor();
    }

    public NemesisAutoBuilder startWith(Command pathCommand) {
        commandSequence.add(Commands.runOnce(NemesisAutoBuilder::startAutoTimer)
                .withName("StartAutoTimer"));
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

    public NemesisAutoBuilder thenPathfindTo(Supplier<Pose2d> targetSupplier) {
        commandSequence.add(Commands.defer(
                () -> PathManager.pathfindToPose(targetSupplier.get()),
                Set.of(RobotState.getDrive())).withName("DynamicPathfind"));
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
     * Adds a conditional command based on remaining time.
     */
    public NemesisAutoBuilder withTimeCheck(double requiredTime, Command command) {
        commandSequence.add(Commands.either(
                command,
                Commands.none(),
                () -> hasTimeFor(requiredTime)).withName("TimeCheck"));
        return this;
    }

    /**
     * Adds a conditional command with fallback.
     */
    public NemesisAutoBuilder withTimeCheck(double requiredTime, Command command, Command fallback) {
        commandSequence.add(Commands.either(
                command,
                fallback,
                () -> hasTimeFor(requiredTime)).withName("TimeCheck"));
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
        // Dynamic scoring auto
        registerAuto("Dynamic Score", createDynamicAuto(Strategy.SCORE));

        // Dynamic passing auto
        registerAuto("Dynamic Pass", createDynamicAuto(Strategy.PASS));

        // Dynamic hybrid auto
        registerAuto("Dynamic Hybrid", createDynamicAuto(Strategy.HYBRID));

        // Simple neutral zone auto using builder
        new NemesisAutoBuilder("SimpleNeutral")
                .startWith(PathManager.pathfindToNeutralZone())
                .thenWait(2.0)
                .thenPath(PathManager.pathfindToHub())
                .withTimeCheck(4.0,
                        PathManager.pathfindToClimb(),
                        Commands.none())
                .buildAndRegister();

        new NemesisAutoBuilder("Fuel Test Auto")
                .thenAction(driveToNearestFuel())
                .thenAction(turn90Degrees())
                .thenAction(driveToNearestFuel())
                .thenAction(turn90Degrees())
                .buildAndRegister();

        AutoConfig.loadAllPaths();
        Optional<AutoConfig.ChoreoTrajectory> choreoPath = AutoConfig.getPath("NewPath");

        NemesisAutoBuilder choreoAuto = new NemesisAutoBuilder("Choreo Path Auto");

        if (choreoPath.isPresent()) {
            List<AutoConfig.TrajectorySample> samples = choreoPath.get().getSamples();
            if (!samples.isEmpty()) {
                choreoAuto.startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(samples.get(0).getPose())));
                for (int i = 1; i < samples.size(); i++) {
                    AutoConfig.TrajectorySample sample = samples.get(i);
                    Command driveToNextWaypoint = PathManager.driveToPoseFallback(sample::getPose);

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
                        choreoAuto.thenDeadline(driveToNextWaypoint, runIntakeCommand);
                    } else {
                        // For all other waypoints, just drive there sequentially.
                        choreoAuto.thenAction(driveToNextWaypoint);
                    }
                }
            }
        } else {
            // Pose2d startPose = new Pose2d(3.22, 4.09, Rotation2d.fromDegrees(0));
            // Pose2d waypoint2 = new Pose2d(2.31, 4.93, Rotation2d.fromDegrees(-90));
            // Pose2d waypoint3 = new Pose2d(2.27, 3.06, Rotation2d.fromDegrees(0));

            // choreoAuto.startWith(Commands.runOnce(() -> RobotState.getDrive().setPose(startPose)))
            //         .thenAction(PathManager.driveToPoseFallback(() -> waypoint2))
            //         .thenAction(PathManager.driveToPoseFallback(() -> waypoint3));
            Logger.recordOutput("Auto/ChoreoExample/Fallback", true);
        }

        choreoAuto.buildAndRegister();

        Logger.recordOutput("Auto/Builder/TotalRegistered", autoRegistry.size());
        Logger.recordOutput("Auto/ExampleAutos/Registered", true);
    }

    private static Command driveToNearestFuel() {
        return Commands.defer(() -> {
            Pose2d currentPose = RobotState.getDrive().getPose();
            Optional<TaskOptimizer.FuelTarget> target = TaskOptimizer.getNearestTarget(currentPose);

            if (target.isPresent()) {
                Pose2d targetPose = target.get().pose();
                return PathManager.driveToPoseFallback(() -> targetPose);
            } else {
                return Commands.none();
            }
        }, Set.<Subsystem>of(RobotState.getDrive()));
    }

    private static Command turn90Degrees() {
        return Commands.defer(() -> {
            Pose2d current = RobotState.getDrive().getPose();
            Pose2d target = new Pose2d(current.getTranslation(),
                    current.getRotation().minus(Rotation2d.fromDegrees(90)));
            return PathManager.driveToPoseFallback(() -> target);
        }, Set.<Subsystem>of(RobotState.getDrive()));
    }
}
