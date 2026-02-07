package frc.robot.Autos;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class AutoStateMachine {

    public enum State {
        IDLE,
        INTAKING,
        SCORING,
        INTAKE_AND_SCORE,
        PASSING,
        TRANSITING,
        CLIMBING
    }

    private State currentState = State.IDLE;

    private State previousState = State.IDLE;

    private final Supplier<Integer> ballCountSupplier;

    private final Supplier<Double> timeRemainingSupplier;

    private static final double CLIMB_TRANSITION_TIME = 3.5;

    private static final int SCORING_THRESHOLD = 4;

    private static final int DEPLETED_THRESHOLD = 1;

    public AutoStateMachine(
            Supplier<Integer> ballCountSupplier,
            Supplier<Double> timeRemainingSupplier) {
        this.ballCountSupplier = ballCountSupplier;
        this.timeRemainingSupplier = timeRemainingSupplier;
    }

    public AutoStateMachine() {
        this.ballCountSupplier = () -> 0;
        this.timeRemainingSupplier = () -> 20.0;
    }

    public State getCurrentState() {
        return currentState;
    }

    public State getPreviousState() {
        return previousState;
    }

    public boolean stateChanged() {
        return currentState != previousState;
    }

    public void transitionTo(State newState) {
        if (newState != currentState) {
            previousState = currentState;
            currentState = newState;
            Logger.recordOutput("AutoStateMachine/State", currentState.name());
            Logger.recordOutput("AutoStateMachine/PreviousState", previousState.name());
            Logger.recordOutput("AutoStateMachine/Transition",
                    previousState.name() + " -> " + currentState.name());
        }
    }

    public void update() {
        previousState = currentState;
        double timeRemaining = timeRemainingSupplier.get();
        int ballCount = ballCountSupplier.get();

        // Log current conditions
        Logger.recordOutput("AutoStateMachine/TimeRemaining", timeRemaining);
        Logger.recordOutput("AutoStateMachine/BallCount", ballCount);

        // Priority 1: Climb transition when time is critical
        if (timeRemaining <= CLIMB_TRANSITION_TIME && currentState != State.CLIMBING) {
            transitionTo(State.CLIMBING);
            return;
        }

        // State-specific transitions
        switch (currentState) {
            case IDLE:
                // Auto hasn't started yet - transition to first state
                transitionTo(State.TRANSITING);
                break;

            case TRANSITING:
                // Transiting is typically followed by command completion
                // State machine waits for external trigger
                break;

            case INTAKING:
                // Transition to scoring when we have enough balls
                if (ballCount >= SCORING_THRESHOLD) {
                    transitionTo(State.TRANSITING);
                }
                break;

            case SCORING:
                // Transition back to intaking when balls depleted
                if (ballCount <= DEPLETED_THRESHOLD) {
                    transitionTo(State.TRANSITING);
                }
                break;

            case INTAKE_AND_SCORE:
                // Combined state - transition when balls depleted
                if (ballCount <= DEPLETED_THRESHOLD) {
                    transitionTo(State.TRANSITING);
                }
                break;

            case PASSING:
                // Transition back when balls depleted
                if (ballCount <= DEPLETED_THRESHOLD) {
                    transitionTo(State.TRANSITING);
                }
                break;

            case CLIMBING:
                // Terminal state - stay here until auto ends
                break;
        }

        Logger.recordOutput("AutoStateMachine/State", currentState.name());
    }

    public void reset() {
        currentState = State.IDLE;
        previousState = State.IDLE;
        Logger.recordOutput("AutoStateMachine/State", "IDLE (reset)");
    }

    public boolean shouldIntake() {
        return currentState == State.INTAKING
                || currentState == State.INTAKE_AND_SCORE
                || currentState == State.TRANSITING;
    }

    public boolean shouldScore() {
        return currentState == State.SCORING || currentState == State.INTAKE_AND_SCORE;
    }

    public boolean isIntakeAndScore() {
        return currentState == State.INTAKE_AND_SCORE;
    }

    public boolean isClimbingOrPreparing() {
        return currentState == State.CLIMBING;
    }

    public boolean hasTimeForCycle() {
        // Estimate 6 seconds for a full intake-score cycle
        return timeRemainingSupplier.get() > CLIMB_TRANSITION_TIME + 6.0;
    }

    public boolean isTimePressured() {
        return timeRemainingSupplier.get() < CLIMB_TRANSITION_TIME + 8.0;
    }

    public Command getDefaultCommandForState() {
        return switch (currentState) {
            case IDLE -> Commands.none();
            case TRANSITING -> Commands.print("State: TRANSITING");
            case INTAKING -> Commands.print("State: INTAKING");
            case SCORING -> Commands.print("State: SCORING");
            case INTAKE_AND_SCORE -> Commands.print("State: INTAKE_AND_SCORE");
            case PASSING -> Commands.print("State: PASSING");
            case CLIMBING -> Commands.print("State: CLIMBING");
        };
    }
}
