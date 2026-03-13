package frc.robot.subsystems.feeder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;

public class FeederIOTalonFX implements FeederIO {
  private final TalonFX talon;
  private final TalonFXConfiguration cfg;
  private double reduction;
  private StatusSignal<Angle> positionRotations;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private StatusSignal<Current> torqueCurrent;
  private StatusSignal<Temperature> tempCelsius;
  private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);
  private double targetRPM = 0.0;
  private LoggedTunableNumber targetRPMTuning = new LoggedTunableNumber("Feeder/targetRPM", 0);

  public FeederIOTalonFX(
      int canId,
      String canBus,
      int currentLimitAmps,
      boolean invert,
      boolean brake,
      double reduction) {
    talon = new TalonFX(canId, new CANBus(canBus));
    cfg = new TalonFXConfiguration();

    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    talon.getConfigurator().apply(cfg);

    positionRotations = talon.getPosition();
    velocity = talon.getVelocity();
    appliedVoltage = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    torqueCurrent = talon.getTorqueCurrent();
    tempCelsius = talon.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, positionRotations, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);
    talon.optimizeBusUtilization(0, 1);
  }

  public void updateInputs(FeederIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(
        positionRotations, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius)
        .isOK();
    inputs.targetRPM = targetRPM;
    inputs.velocityRPM = (velocity.getValueAsDouble() / reduction) * 60;
    inputs.velocityRadsPerSec = Units.rotationsToRadians(velocity.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
  }

  @Override
  public void setRPM(double rpm) {
    double targetRPS = (rpm * reduction) / 60.0;
    talon.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = rpm;
  }

  @Override
  public void setVoltage(double voltage) {
    talon.setVoltage(voltage);
  }

  @Override
  public void setRPMTuning() {
    double targetRPS = (targetRPMTuning.get() * reduction) / 60.0;
    talon.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = targetRPMTuning.get();
  }

  @Override
  public void stop() {
    talon.set(0);
  }
}
