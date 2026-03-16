package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.SubsystemConstants;

public class Spindexer extends SubsystemBase {
  public SpindexerIO io;
  private SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

  private double overcurrentStartTime = -1;
  private boolean isDejamming = false;
  private double dejamEndTime = -1;

  public Spindexer(SpindexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);

    double now = Timer.getFPGATimestamp();

    if (isDejamming) {
      io.setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_DEJAM_VOLTAGE);
      Logger.recordOutput("Spindexer/Dejamming", true);
      if (now >= dejamEndTime) {
        isDejamming = false;
        overcurrentStartTime = -1;
      }
      return;
    }

    Logger.recordOutput("Spindexer/Dejamming", false);

    if (inputs.supplyCurrentAmps > SubsystemConstants.SpindexerConstants.DEJAM_CURRENT_THRESHOLD_AMPS) {
      if (overcurrentStartTime < 0) {
        overcurrentStartTime = now;
      } else if (now - overcurrentStartTime >= SubsystemConstants.SpindexerConstants.DEJAM_OVERCURRENT_TIME_SEC) {
        isDejamming = true;
        dejamEndTime = now + SubsystemConstants.SpindexerConstants.DEJAM_RUN_TIME_SEC;
      }
    } else {
      overcurrentStartTime = -1;
    }
  }

  public Command runSpindexerVoltage(double voltage) {
    return run(() -> io.setVoltage(voltage));
  }

  public SpindexerIO getIO() {
    return io;
  }

  public double getVoltage() {
    return inputs.appliedVoltage;
  }

  public double getSupplyCurrentAmps() {
    return inputs.supplyCurrentAmps;
  }

  public boolean isDejamming() {
    return isDejamming;
  }
}
