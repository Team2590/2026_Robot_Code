package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotState;
import frc.robot.subsystems.spindexer.Spindexer;

/**
 * Command factory for spindexer operations.
 * 
 * <p>Provides commands for controlling the spindexer subsystem using a command-based pattern.
 */
public class SpindexerCommands {
  private SpindexerCommands() {}

  /**
   * Creates a command that runs the spindexer at the specified voltage continuously.
   * 
   * @param voltage The voltage to apply to the spindexer
   * @return Command that runs the spindexer at the specified voltage
   */
  public static Command runSpindexerVoltage(double voltage) {
    return Commands.run(
        () -> RobotState.getSpindexer().runSpindexerVoltage(voltage),
        RobotState.getSpindexer())
        .withName("Run Spindexer");
  }

  /**
   * Creates a command that stops the spindexer.
   * 
   * @return Command that stops the spindexer
   */
  public static Command stopSpindexer() {
    return Commands.runOnce(
        () -> RobotState.getSpindexer().runSpindexerVoltage(0.0),
        RobotState.getSpindexer())
        .withName("Stop Spindexer");
  }
}
