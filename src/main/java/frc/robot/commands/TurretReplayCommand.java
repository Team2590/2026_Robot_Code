package frc.robot.commands;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

import java.io.File;
import java.io.IOException;

public class TurretReplayCommand extends Command {

    private static final String JSON_FILENAME = "turret_replay.json";
    private static final double TOLERANCE_DEG = 4.0;

    private double[] setpointsDeg = new double[0];
    private double[] velocitiesDegPerSec = new double[0];
    private int index;
    private int inWindowCount;
    private int totalCount;
    private double maxAbsError;

    public TurretReplayCommand() {
        addRequirements(RobotState.getTurret());
    }

    @Override
    public void initialize() {
        loadSetpoints();

        index = 0;
        inWindowCount = 0;
        totalCount = 0;
        maxAbsError = 0.0;

        Logger.recordOutput("TurretReplay/totalSetpoints", setpointsDeg.length);
        Logger.recordOutput("TurretReplay/durationSec", setpointsDeg.length * 0.02);
        Logger.recordOutput("TurretReplay/status", "RUNNING");
    }

    @Override
    public void execute() {
        if (index >= setpointsDeg.length) return;

        double targetPos = setpointsDeg[index];
        double targetVel = (index < velocitiesDegPerSec.length) ? velocitiesDegPerSec[index] : 0.0;

        RobotState.getTurret().getIO().setPositionDegrees(targetPos, targetVel);

        double actual = RobotState.getTurret().getPositionDegreesRobotRelative();
        double error = targetPos - actual;
        double absError = Math.abs(error);

        totalCount++;
        if (absError <= TOLERANCE_DEG) inWindowCount++;
        if (absError > maxAbsError) maxAbsError = absError;

        double trackingPct = 100.0 * inWindowCount / totalCount;

        Logger.recordOutput("TurretReplay/targetDeg", targetPos);
        Logger.recordOutput("TurretReplay/targetVelDegPerSec", targetVel);
        Logger.recordOutput("TurretReplay/actualDeg", actual);
        Logger.recordOutput("TurretReplay/errorDeg", error);
        Logger.recordOutput("TurretReplay/inWindowPct", trackingPct);
        Logger.recordOutput("TurretReplay/index", index);

        index++;
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getTurret().getIO().stop();

        double finalPct = totalCount > 0 ? 100.0 * inWindowCount / totalCount : 0.0;

        Logger.recordOutput("TurretReplay/Final/trackingPct", finalPct);
        Logger.recordOutput("TurretReplay/Final/maxAbsErrorDeg", maxAbsError);
        Logger.recordOutput("TurretReplay/Final/totalCycles", totalCount);
        Logger.recordOutput("TurretReplay/status", interrupted ? "INTERRUPTED" : "COMPLETED");

        System.out.printf(
                "[TurretReplay] DONE — tracking: %.1f%% within ±%.0f°, max error: %.2f°, cycles: %d%n",
                finalPct, TOLERANCE_DEG, maxAbsError, totalCount);
    }

    @Override
    public boolean isFinished() {
        return index >= setpointsDeg.length;
    }

    private void loadSetpoints() {
        File file = new File(Filesystem.getDeployDirectory(), JSON_FILENAME);
        if (!file.exists()) {
            System.err.println("[TurretReplay] JSON not found: " + file.getAbsolutePath());
            Logger.recordOutput("TurretReplay/loadError", "File not found: " + file.getAbsolutePath());
            setpointsDeg = new double[0];
            velocitiesDegPerSec = new double[0];
            return;
        }

        try {
            ObjectMapper mapper = new ObjectMapper();
            JsonNode root = mapper.readTree(file);

            JsonNode desc = root.get("description");
            if (desc != null) {
                Logger.recordOutput("TurretReplay/source", desc.asText());
                System.out.println("[TurretReplay] Source: " + desc.asText());
            }

            JsonNode posArr = root.get("setpointsDeg");
            if (posArr == null || !posArr.isArray()) {
                Logger.recordOutput("TurretReplay/loadError", "Missing 'setpointsDeg' array");
                setpointsDeg = new double[0];
                velocitiesDegPerSec = new double[0];
                return;
            }
            setpointsDeg = new double[posArr.size()];
            for (int i = 0; i < posArr.size(); i++) {
                setpointsDeg[i] = posArr.get(i).asDouble();
            }

            JsonNode velArr = root.get("velocitiesDegPerSec");
            if (velArr != null && velArr.isArray()) {
                velocitiesDegPerSec = new double[velArr.size()];
                for (int i = 0; i < velArr.size(); i++) {
                    velocitiesDegPerSec[i] = velArr.get(i).asDouble();
                }
            } else {
                velocitiesDegPerSec = new double[0];
            }

            System.out.printf("[TurretReplay] Loaded %d setpoints (%.1f s)%n",
                    setpointsDeg.length, setpointsDeg.length * 0.02);

        } catch (IOException e) {
            Logger.recordOutput("TurretReplay/loadError", e.getMessage());
            System.err.println("[TurretReplay] Failed to parse JSON: " + e.getMessage());
            setpointsDeg = new double[0];
            velocitiesDegPerSec = new double[0];
        }
    }
}
