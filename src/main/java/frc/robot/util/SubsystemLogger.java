package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.littletonrobotics.junction.Logger;

public final class SubsystemLogger {
  private SubsystemLogger() {}

  public static void recordOwner(String logTable, Subsystem subsystem) {
    Command c = CommandScheduler.getInstance().requiring(subsystem);
    Logger.recordOutput(logTable + "/OwnerCommand", c != null ? c.getName() : "<none>");
  }
}
