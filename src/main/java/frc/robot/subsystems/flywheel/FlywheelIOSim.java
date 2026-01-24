package frc.robot.subsystems.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants;

public class FlywheelIOSim implements FlywheelIO {
  private final FlywheelSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(
      Constants.ControlConstants.FLYWHEEL_SIM_KP,
      Constants.ControlConstants.FLYWHEEL_SIM_KI,
      Constants.ControlConstants.FLYWHEEL_SIM_KD);
  private double targetRadsPerSec = 0.0;

  public FlywheelIOSim(double reduction, double inertia) {
    DCMotor motorModel = DCMotor.getKrakenX60(1);
    var plant = LinearSystemId.createFlywheelSystem(motorModel, inertia, reduction);
    sim = new FlywheelSim(plant, motorModel, reduction);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    sim.update(Constants.ControlConstants.SIM_UPDATE_PERIOD);
    inputs.connected = true;
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(sim.getAngularVelocityRadPerSec(), targetRadsPerSec);
      double ffvolts = (targetRadsPerSec / Units.rotationsPerMinuteToRadiansPerSecond(Constants.ControlConstants.FLYWHEEL_MAX_RPM)) * Constants.ElectricalConstants.BATTERY_VOLTAGE;
      appliedVoltage = MathUtil.clamp(pidVolts + ffvolts, Constants.ElectricalConstants.FLYWHEEL_MIN_VOLTAGE, Constants.ElectricalConstants.MAX_VOLTAGE);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
  }

  public void setRPM(double rpm){
    closedLoop = true;
    targetRadsPerSec=(Units.rotationsPerMinuteToRadiansPerSecond(rpm));
  }

  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVoltage = MathUtil.clamp(volts, Constants.ElectricalConstants.FLYWHEEL_MIN_VOLTAGE, Constants.ElectricalConstants.MAX_VOLTAGE);
  }


  public void stop() {
    sim.setInputVoltage(Constants.ControlConstants.RESET_POSITION);
  }
}
