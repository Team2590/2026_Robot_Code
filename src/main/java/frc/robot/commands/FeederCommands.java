package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotState;
import frc.robot.subsystems.feeder.Feeder;

/**
 * Command factory for feeder operations.
 * 
 * <p>Provides commands for controlling the feeder subsystem using a command-based pattern.
 */
public class FeederCommands {
  private FeederCommands() {}

  /**
   * Creates a command that runs the feeder at the specified voltage continuously.
   * 
   * @param voltage The voltage to apply to the feeder
   * @return Command that runs the feeder at the specified voltage
   */
  public static Command runFeederVoltage(double voltage) {
    return Commands.run(
        () -> RobotState.getFeeder().runFeederVoltage(voltage),
        RobotState.getFeeder())
        .withName("Run Feeder");
  }

  /**
   * Creates a command that stops the feeder.
   * 
   * @return Command that stops the feeder
   */
  public static Command stopFeeder() {
    return Commands.runOnce(
        () -> RobotState.getFeeder().runFeederVoltage(0.0),
        RobotState.getFeeder())
        .withName("Stop Feeder");
  }
}
