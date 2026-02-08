package frc.robot.subsystems.feeder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;

public class FeederIOTalonFX implements FeederIO {
  private final TalonFX talon;
  private StatusSignal<Angle> position;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private StatusSignal<Current> torqueCurrent;
  private StatusSignal<Temperature> tempCelsius;

  // Feedforward gains
  // kS: Static friction compensation (volts) - typically 0.1-0.5V
  // kV: Velocity feedforward (V/(rot/s)) - critical for reaching target RPM
  private LoggedTunableNumber kS =
      new LoggedTunableNumber("Feeder/kS", 0.1);
  private LoggedTunableNumber kV =
      new LoggedTunableNumber("Feeder/kV", 0.2);
  private LoggedTunableNumber kG = new LoggedTunableNumber("Feeder/kG", 0);
  // PID gains
  private LoggedTunableNumber kP = new LoggedTunableNumber("Feeder/kP", 1);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Feeder/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Feeder/kD", 0);
  // Velocity filter time constant (seconds)
  private LoggedTunableNumber velocityFilterTimeConstant =
      new LoggedTunableNumber("Feeder/velocityFilterTimeConstant", 0.1);

  private double reduction;
  TalonFXConfiguration cfg = new TalonFXConfiguration();
  private Slot0Configs slot0Configs = cfg.Slot0;
  private FeedbackConfigs feedbackConfigs = cfg.Feedback;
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
    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kG = kG.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();

    feedbackConfigs.SensorToMechanismRatio = 1.0;
    feedbackConfigs.RotorToSensorRatio = 1.0;
    feedbackConfigs.VelocityFilterTimeConstant = velocityFilterTimeConstant.get();

    talon = new TalonFX(canId, new CANBus(canBus));
    talon.getConfigurator().apply(cfg);

    position = talon.getPosition();
    velocity = talon.getVelocity();
    appliedVoltage = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    torqueCurrent = talon.getTorqueCurrent();
    tempCelsius = talon.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);
    talon.optimizeBusUtilization(0, 1);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius)
            .isOK();
    inputs.velocityRPM = (velocity.getValueAsDouble() / reduction) * 60;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
    inputs.targetRPM = targetRPM;
    updateTunableNumbers();
  }

  private void updateTunableNumbers() {
    boolean configChanged = false;

    if (kS.hasChanged(0)) {
      slot0Configs.kS = kS.get();
      configChanged = true;
    }

    if (kV.hasChanged(0)) {
      slot0Configs.kV = kV.get();
      configChanged = true;
    }

    if (kG.hasChanged(0)) {
      slot0Configs.kG = kG.get();
      configChanged = true;
    }

    if (kP.hasChanged(0)) {
      slot0Configs.kP = kP.get();
      configChanged = true;
    }

    if (kI.hasChanged(0)) {
      slot0Configs.kI = kI.get();
      configChanged = true;
    }

    if (kD.hasChanged(0)) {
      slot0Configs.kD = kD.get();
      configChanged = true;
    }

    if (velocityFilterTimeConstant.hasChanged(0)) {
      feedbackConfigs.VelocityFilterTimeConstant = velocityFilterTimeConstant.get();
      configChanged = true;
    }

    if (configChanged) {
      talon.getConfigurator().apply(cfg);
    }
  }

  @Override
  public void setRPM(double rpm) {
    double targetRPS = (rpm * reduction) / 60.0;
    talon.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = rpm;
  }

  public void setRPMTuning() {
    double targetRPS = (targetRPMTuning.get() * reduction) / 60.0;
    talon.setControl(velocityVoltageRequest.withVelocity(targetRPS));
  }

  @Override
  public void stop() {
    talon.stopMotor();
  }
}
