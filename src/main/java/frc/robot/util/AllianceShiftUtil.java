package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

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

    private static final Timer autoTimer = new Timer();
    private static final Timer teleopTimer = new Timer();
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
    private static double teleopTimerOffset = 0.0;

    private static boolean wasInAuto = false;
    private static boolean wasInTeleop = false;

    private static Optional<Alliance> manualFirstInactiveAlliance = Optional.empty();

    private static final edu.wpi.first.networktables.NetworkTableEntry overrideEntry = edu.wpi.first.networktables.NetworkTableInstance
            .getDefault()
            .getTable("SmartDashboard").getEntry("AllianceShiftOverride");

    public static void setManualFirstInactiveAlliance(Alliance alliance) {
        manualFirstInactiveAlliance = Optional.ofNullable(alliance);
    }

    private static LoggedTunableNumber hubActiveOverride = new LoggedTunableNumber("AllianceShift/hubActiveOveerride", 0);

    public static Command weLostAuto() {
        return Commands.runOnce(() -> {
            if (DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get().equals(Alliance.Blue)) {
                setManualFirstInactiveAlliance(Alliance.Red);
            } else {
                setManualFirstInactiveAlliance(Alliance.Blue);
            }
        });
    }

    public static Command weWonAuto() {
        return Commands.runOnce(() -> {
            if (DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get().equals(Alliance.Blue)) {
                setManualFirstInactiveAlliance(Alliance.Blue);
            } else {
                setManualFirstInactiveAlliance(Alliance.Red);
            }
        });
    }

    public static void clearManualOverride() {
        manualFirstInactiveAlliance = Optional.empty();
    }

    public static Optional<Alliance> getFirstInactiveAlliance() {
        if (manualFirstInactiveAlliance.isPresent()) {
            return manualFirstInactiveAlliance;
        }

        String gameData = DriverStation.getGameSpecificMessage();
        if (gameData.length() > 0) {
            char ch = gameData.charAt(0);
            if (ch == 'R') {
                return Optional.of(Alliance.Red);
            } else if (ch == 'B') {
                return Optional.of(Alliance.Blue);
            }
        }

        int ntOverride = (int) overrideEntry.getDouble(0);
        if (ntOverride == 1) {
            return Optional.of(Alliance.Red);
        } else if (ntOverride == 2) {
            return Optional.of(Alliance.Blue);
        }

        return Optional.empty();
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
        teleopTimerOffset = 0;
        autoTimer.restart();
        teleopTimer.stop();
        teleopTimer.reset();
        wasInAuto = false;
        wasInTeleop = false;
    }

    private static void handleModeTransitions() {
        boolean inAuto = DriverStation.isAutonomousEnabled();
        boolean inTeleop = DriverStation.isTeleopEnabled();

        if (inAuto && !wasInAuto) {
            autoTimer.restart();
        }

        if (inTeleop && !wasInTeleop) {
            teleopTimerOffset = 0;
            teleopTimer.restart();
        }

        wasInAuto = inAuto;
        wasInTeleop = inTeleop;
    }

    private static boolean[] getSchedule() {
        return isOurAllianceActiveFirst() ? ACTIVE_FIRST_SCHEDULE : INACTIVE_FIRST_SCHEDULE;
    }

    private static ShiftInfo computeShiftInfo(
            boolean[] schedule, double[] startTimes, double[] endTimes) {
        handleModeTransitions();

        double stateTimeElapsed = 0.0;
        double stateTimeRemaining = 0.0;
        boolean hubActive = false;
        ShiftPhase currentPhase = ShiftPhase.DISABLED;

        if (DriverStation.isAutonomousEnabled()) {
            double autoElapsed = autoTimer.get();
            stateTimeElapsed = Math.max(0, autoElapsed);
            stateTimeRemaining = Math.max(0, AUTO_DURATION - autoElapsed);
            hubActive = true;
            currentPhase = ShiftPhase.AUTO;
        } else if (DriverStation.isTeleopEnabled()) {
            double timerValue = teleopTimer.get();
            double currentTime = timerValue - teleopTimerOffset;

            double fieldTeleopTime = TELEOP_DURATION - DriverStation.getMatchTime();
            if (Math.abs(fieldTeleopTime - currentTime) >= TIME_RESET_THRESHOLD
                    && fieldTeleopTime <= (TELEOP_DURATION - 5)
                    && DriverStation.isFMSAttached()) {
                teleopTimerOffset += currentTime - fieldTeleopTime;
                currentTime = timerValue - teleopTimerOffset;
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

            stateTimeElapsed = Math.max(0, stateTimeElapsed);
            stateTimeRemaining = Math.max(0, stateTimeRemaining);

            hubActive = schedule[shiftIndex];
            currentPhase = PHASES[shiftIndex];
        }

        hubActive = hubActiveOverride.get() == 1 ? true : hubActive;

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