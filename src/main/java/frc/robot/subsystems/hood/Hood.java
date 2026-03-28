package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.Logger;

import frc.robot.util.SubsystemLogger;
import frc.robot.PhysicalConstants;
import frc.robot.SubsystemConstants;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hood extends SubsystemBase {
  private final HoodIO io;
  private HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
    SubsystemLogger.recordOwner("Hood", this);
  }

  public void setPositionDegrees(double degrees) {
    double limitDegrees = Math.max(PhysicalConstants.HOOD_MIN, Math.min(degrees, PhysicalConstants.HOOD_MAX));
    io.setPositionDegrees(limitDegrees);
  }

  public Command lowerHood() {
    return run(() -> io.setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1));
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public double getCharacterizationVelocity() {
    return inputs.velocityRotationsPerSec;
  }

  public boolean atTarget() {
    double targetDegrees = inputs.targetDegrees;
    return Math.abs(inputs.positionDegrees - targetDegrees) <= 0.4;
  }

  public HoodIO getIO() {
    return io;
  }

  public double getPositionDegrees() {
    return inputs.positionDegrees;
  }

  public Rotation3d getHoodRotation3d() {
    return new Rotation3d(Units.degreesToRadians(getPositionDegrees()), 0, 0);
  }
}
