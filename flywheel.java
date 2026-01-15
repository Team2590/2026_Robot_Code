package frc.robot.subsystems.Flywheel;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.util.HelperFn;
import frc.robot.util.LoggedTunableNumber;

import java.lang.Thread.State;
import java.lang.annotation.Target;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;


public class Flywheel extends SubsystemBase{
    private final FlywheelIO io;
    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
    private final SimpleMotorFeedforward ff;
    private flywheelState state = flywheelState.STOP;

}

  public static enum flywheelState {
    STOP,
    MANUAL,
    APPROACHING_SETPOINT,
    AT_SETPOINT
  }

public Flywheel(FlywheelIO io) {
    this.io = io;
    switch (Constants.currentMode) {
      case REAL:
        ff = new SimpleMotorFeedforward(0.2, 0.03);
        io.configurePID(0, 0.0, 0.0);
        break;
      case SIM:
        ffModel = new SimpleMotorFeedforward(0.0, 0.03);
        io.configurePID(0.5, 0.0, 0.0);
        break;
      default:
        ff = new SimpleMotorFeedforward(0.0, 0.0);
        break;
    }
}

@Override
  public void periodic() {
    io.updateInputs(inputs);

    switch (state) {
      case MANUAL:
        // io.setSetpoint(inputs.velocity); // will change to manual output
        break;
      case STOP:
        io.stop();
        break;
      case APPROACHING_SETPOINT:
        runVelocity(TargetRPM);
        if (AT_SETPOINT()) {
          state = flywheelState.AT_SETPOINT;
        }
        break;
      case AT_SETPOINT:
        runVelocity(currentSetpoint);
        if (!AT_SETPOINT()) {
          state = flywheelState.APPROACHING_SETPOINT;
        }
        break;
    }
  }

  public void setRPM(double RPM){
    targetRPM = rpm;
    if(rpm<=0){
        State=flywheelState.STOP;
    }
    if(rpm>=0){
        state=flywheelState.APPROACHING_SETPOINT;
    }
  }

  public void runVolts(double volts) {
    state=flywheelState.MANUAL;
    io.setVoltage(volts);
  }

  public void stop(){
    targetRPM=0;
    state=flywheelState.STOP;
    io.stop;
  }

  private void runVelocity(double rpm){
    var RadPerSec = Units.rotationsPerMinuteToRadiansPerSecond(rpm);
    io.setVelocity(RadPerSec, ff.calculate(RadPerSec));
  }

  public double getRPM() {
    return Units.radiansPerSecondToRotationsPerMinute(inputs.RadPerSec);
  }

  private boolean AT_SETPOINT(){
    return math.abs(getRPM()-targetRPM)<100;
  }

  public flywheelState geState(){
    return State;
  }
}
