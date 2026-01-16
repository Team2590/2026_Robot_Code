package frc.robot.subsystems.Hood;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Hood extends SubsystemBase {
  private final HoodIO io;
  private HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
  private LoggedTunableNumber runVoltage =
      new LoggedTunableNumber("Hood/runVoltage", Constants.ClimbConstantsLeonidas.CLIMB_VOLTAGE);
  // private DigitalInput climbLimitSwitch = new DigitalInput(0);

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
    // Logger.recordOutput("Climb/LimitSwitch", climbLimitSwitch.get());
  }

  public Command runHood(double voltage) {
    return runEnd(() -> io.setVoltage(runVoltage.get()), io::stop);
  }

  public Command runHoodVoltage(double voltage) {
    return runEnd(() -> io.setVoltage(voltage), io::stop);
  }

  public Command resetRotationCount() {
    return runOnce(io::resetRotationCount);
  }

  public double getRotationCount() {
    return inputs.rotationCount;
  }

  public void resetRotationCountFunction() {
    io.resetRotationCount();
  }

  // public boolean getLimitSwitchValue() {
  //   return climbLimitSwitch.get();
  // }

  public HoodIO getIO() {
    return io;
  }
}