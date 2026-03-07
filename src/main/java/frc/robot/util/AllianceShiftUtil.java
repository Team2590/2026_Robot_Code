package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import java.util.Optional;

public class AllianceShiftUtil {
    public enum ShiftPhase {
        TRANSITION,
        SHIFT1,
        SHIFT2,
        SHIFT3,
        SHIFT4,
        ENDGAME,
        AUTO,
        DISABLED
    }

    public record ShiftInfo(
            ShiftPhase currentPhase, double elapsedTime, double remainingTime, boolean hubActive) {
    }

    private static final Timer shiftTimer = new Timer();
    private static final ShiftPhase[] PHASES = ShiftPhase.values();

    private static final double[] SHIFT_START_TIMES = { 0.0, 10.0, 35.0, 60.0, 85.0, 110.0 };
    private static final double[] SHIFT_END_TIMES = { 10.0, 35.0, 60.0, 85.0, 110.0, 140.0 };

    private static final double APPROACHING_ACTIVE = -1.0; // TODO Change to actual time (this is for when shift is
                                                           // starting)
    private static final double ENDING_ACTIVE = 3.0; // TODO Change to actual time(this is for when shift is ending)

    public static final double AUTO_DURATION = 20.0;
    public static final double TELEOP_DURATION = 140.0;

    private static final boolean[] ACTIVE_FIRST_SCHEDULE = { true, true, false, true, false, true };
    private static final boolean[] INACTIVE_FIRST_SCHEDULE = { true, false, true, false, true, true };

    private static final double TIME_RESET_THRESHOLD = 3.0;
    private static double shiftTimerOffset = 0.0;

    private static Optional<Alliance> manualFirstInactiveAlliance = Optional.empty();

    public static void setManualFirstInactiveAlliance(Alliance alliance) {
        manualFirstInactiveAlliance = Optional.ofNullable(alliance);
    }

    public static void clearManualOverride() {
        manualFirstInactiveAlliance = Optional.empty();
    }

    public static Optional<Alliance> getFirstInactiveAlliance() {
        String gameData = DriverStation.getGameSpecificMessage();
        if (gameData.length() > 0) {
            char ch = gameData.charAt(0);
            if (ch == 'R') {
                return Optional.of(Alliance.Red);
            } else if (ch == 'B') {
                return Optional.of(Alliance.Blue);
            }
        }

        return manualFirstInactiveAlliance;
    }

    public static boolean isOurAllianceActiveFirst() {
        Alliance ourAlliance = DriverStation.getAlliance().orElse(Alliance.Blue);
        Optional<Alliance> firstInactive = getFirstInactiveAlliance();

        if (firstInactive.isEmpty()) {
            return true;
        }

        return firstInactive.get() != ourAlliance;
    }

    public static void initialize() {
        shiftTimerOffset = 0;
        shiftTimer.restart();
    }

    private static boolean[] getSchedule() {
        return isOurAllianceActiveFirst() ? ACTIVE_FIRST_SCHEDULE : INACTIVE_FIRST_SCHEDULE;
    }

    private static ShiftInfo computeShiftInfo(
            boolean[] schedule, double[] startTimes, double[] endTimes) {
        double timerValue = shiftTimer.get();
        double currentTime = timerValue - shiftTimerOffset;
        double stateTimeElapsed = currentTime;
        double stateTimeRemaining = 0.0;
        boolean hubActive = false;
        ShiftPhase currentPhase = ShiftPhase.DISABLED;

        if (DriverStation.isAutonomousEnabled()) {
            stateTimeElapsed = currentTime;
            stateTimeRemaining = AUTO_DURATION - currentTime;
            hubActive = true;
            currentPhase = ShiftPhase.AUTO;
        } else if (DriverStation.isEnabled()) {
            double fieldTeleopTime = TELEOP_DURATION - DriverStation.getMatchTime();
            if (Math.abs(fieldTeleopTime - currentTime) >= TIME_RESET_THRESHOLD
                    && fieldTeleopTime <= (TELEOP_DURATION - 5)
                    && DriverStation.isFMSAttached()) {
                shiftTimerOffset += currentTime - fieldTeleopTime;
                currentTime = timerValue - shiftTimerOffset;
            }

            int shiftIndex = -1;
            for (int i = 0; i < startTimes.length; i++) {
                if (currentTime >= startTimes[i] && currentTime < endTimes[i]) {
                    shiftIndex = i;
                    break;
                }
            }
            if (shiftIndex < 0) {
                shiftIndex = startTimes.length - 1;
            }

            stateTimeElapsed = currentTime - startTimes[shiftIndex];
            stateTimeRemaining = endTimes[shiftIndex] - currentTime;

            if (shiftIndex > 0 && schedule[shiftIndex] == schedule[shiftIndex - 1]) {
                stateTimeElapsed = currentTime - startTimes[shiftIndex - 1];
            }

            if (shiftIndex < endTimes.length - 1 && schedule[shiftIndex] == schedule[shiftIndex + 1]) {
                stateTimeRemaining = endTimes[shiftIndex + 1] - currentTime;
            }

            hubActive = schedule[shiftIndex];
            currentPhase = PHASES[shiftIndex];
        }

        return new ShiftInfo(currentPhase, stateTimeElapsed, stateTimeRemaining, hubActive);
    }

    public static ShiftInfo getShiftInfo() {
        return computeShiftInfo(getSchedule(), SHIFT_START_TIMES, SHIFT_END_TIMES);
    }

    public static ShiftInfo getShiftedShiftInfo() {
        boolean[] schedule = getSchedule();

        if (schedule[1]) {
            double[] shiftedStarts = {
                    0.0,
                    10.0,
                    35.0 + ENDING_ACTIVE,
                    60.0 + APPROACHING_ACTIVE,
                    85.0 + ENDING_ACTIVE,
                    110.0 + APPROACHING_ACTIVE
            };
            double[] shiftedEnds = {
                    10.0,
                    35.0 + ENDING_ACTIVE,
                    60.0 + APPROACHING_ACTIVE,
                    85.0 + ENDING_ACTIVE,
                    110.0 + APPROACHING_ACTIVE,
                    140.0
            };
            return computeShiftInfo(schedule, shiftedStarts, shiftedEnds);
        }

        double[] shiftedStarts = {
                0.0,
                10.0 + ENDING_ACTIVE,
                35.0 + APPROACHING_ACTIVE,
                60.0 + ENDING_ACTIVE,
                85.0 + APPROACHING_ACTIVE,
                110.0
        };
        double[] shiftedEnds = {
                10.0 + ENDING_ACTIVE,
                35.0 + APPROACHING_ACTIVE,
                60.0 + ENDING_ACTIVE,
                85.0 + APPROACHING_ACTIVE,
                110.0,
                140.0
        };
        return computeShiftInfo(schedule, shiftedStarts, shiftedEnds);
    }
}