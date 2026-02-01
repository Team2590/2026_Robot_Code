package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotState;
import frc.robot.subsystems.intake.Intake;

/**
 * Command factory for intake operations.
 * 
 * <p>Provides commands for controlling the intake subsystem using a command-based pattern.
 */
public class IntakeCommands {
  private IntakeCommands() {}

  /**
   * Creates a command that runs intake 0 at the specified voltage continuously.
   * 
   * @param voltage The voltage to apply to intake 0
   * @return Command that runs intake 0 at the specified voltage
   */
  public static Command runIntake0Voltage(double voltage) {
    return Commands.run(
        () -> RobotState.getIntake().runIntake0Voltage(voltage),
        RobotState.getIntake())
        .withName("Run Intake 0");
  }

  /**
   * Creates a command that runs intake 1 at the specified voltage continuously.
   * 
   * @param voltage The voltage to apply to intake 1
   * @return Command that runs intake 1 at the specified voltage
   */
  public static Command runIntake1Voltage(double voltage) {
    return Commands.run(
        () -> RobotState.getIntake().runIntake1Voltage(voltage),
        RobotState.getIntake())
        .withName("Run Intake 1");
  }

  /**
   * Creates a command that runs both intake motors at the specified voltage continuously.
   * 
   * @param voltage The voltage to apply to both intake motors
   * @return Command that runs both intake motors at the specified voltage
   */
  public static Command runBothIntakesVoltage(double voltage) {
    return Commands.run(
        () -> {
          RobotState.getIntake().runIntake0Voltage(voltage);
          RobotState.getIntake().runIntake1Voltage(voltage);
        },
        RobotState.getIntake())
        .withName("Run Both Intakes");
  }

  /**
   * Creates a command that stops intake 0.
   * 
   * @return Command that stops intake 0
   */
  public static Command stopIntake0() {
    return Commands.runOnce(
        () -> RobotState.getIntake().runIntake0Voltage(0.0),
        RobotState.getIntake())
        .withName("Stop Intake 0");
  }

  /**
   * Creates a command that stops intake 1.
   * 
   * @return Command that stops intake 1
   */
  public static Command stopIntake1() {
    return Commands.runOnce(
        () -> RobotState.getIntake().runIntake1Voltage(0.0),
        RobotState.getIntake())
        .withName("Stop Intake 1");
  }

  /**
   * Creates a command that stops both intake motors.
   * 
   * @return Command that stops both intake motors
   */
  public static Command stopBothIntakes() {
    return Commands.runOnce(
        () -> {
          RobotState.getIntake().runIntake0Voltage(0.0);
          RobotState.getIntake().runIntake1Voltage(0.0);
        },
        RobotState.getIntake())
        .withName("Stop Both Intakes");
  }
}
