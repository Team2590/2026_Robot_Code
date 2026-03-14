package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;

/** Runs the spindexer and feeder in reverse at de-jam voltage for a fixed duration, then ends. */
public class SpindexerDejamForDuration extends Command {
  private final double durationSec;
  private double endTime = -1;

  public SpindexerDejamForDuration() {
    this(SubsystemConstants.SpindexerConstants.DEJAM_RUN_TIME_SEC);
  }

  public SpindexerDejamForDuration(double durationSec) {
    this.durationSec = durationSec;
    addRequirements(RobotState.getSpindexer(), RobotState.getFeeder());
  }

  @Override
  public void initialize() {
    endTime = Timer.getFPGATimestamp() + durationSec;
  }

  @Override
  public void execute() {
    RobotState.getSpindexer()
        .getIO()
        .setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_DEJAM_VOLTAGE);
    RobotState.getFeeder()
        .getIO()
        .setVoltage(SubsystemConstants.FeederConstants.FEEDER_DEJAM_VOLTAGE);
  }

  @Override
  public boolean isFinished() {
    return Timer.getFPGATimestamp() >= endTime;
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getSpindexer().getIO().stop();
    RobotState.getFeeder().getIO().stop();
  }
}
