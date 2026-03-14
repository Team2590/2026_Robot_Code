package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;

/**
 * Watches spindexer current and schedules a de-jam when over threshold for
 * DEJAM_OVERCURRENT_TIME_SEC. Has no requirements so it does not interrupt
 * normal spindexer use; the scheduled de-jam command will interrupt feed/etc.
 */
public class SpindexerDejamWatcher extends Command {
  private double overcurrentStartTime = -1;
  private double lastDejamEndTime = -1;

  public SpindexerDejamWatcher() {
    // No requirements - we only read current and schedule other commands
  }

  @Override
  public void execute() {
    double now = Timer.getFPGATimestamp();
    double currentAmps = RobotState.getSpindexer().getSupplyCurrentAmps();
    double threshold = SubsystemConstants.SpindexerConstants.DEJAM_CURRENT_THRESHOLD_AMPS;
    double overcurrentTime = SubsystemConstants.SpindexerConstants.DEJAM_OVERCURRENT_TIME_SEC;
    double dejameRunTime = SubsystemConstants.SpindexerConstants.DEJAM_RUN_TIME_SEC;

    // Don't retrigger during or shortly after a de-jam
    if (lastDejamEndTime > 0 && now < lastDejamEndTime) {
      return;
    }
    if (lastDejamEndTime > 0 && now >= lastDejamEndTime) {
      lastDejamEndTime = -1;
    }

    if (currentAmps > threshold) {
      if (overcurrentStartTime < 0) {
        overcurrentStartTime = now;
      } else if (now - overcurrentStartTime >= overcurrentTime) {
        CommandScheduler.getInstance().schedule(new SpindexerDejamForDuration());
        lastDejamEndTime = now + dejameRunTime;
        overcurrentStartTime = -1;
      }
    } else {
      overcurrentStartTime = -1;
    }
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public boolean runsWhenDisabled() {
    return false;
  }
}
