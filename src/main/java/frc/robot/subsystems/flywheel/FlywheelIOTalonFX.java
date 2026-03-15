package frc.robot.subsystems.flywheel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

import frc.robot.util.LoggedTunableNumber;

public class FlywheelIOTalonFX implements FlywheelIO {
  private final TalonFX leader;
  private final TalonFX follower;
  private StatusSignal<Angle> position;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private StatusSignal<Current> torqueCurrent;
  private StatusSignal<Temperature> tempCelsius;

  private LoggedTunableNumber kS = new LoggedTunableNumber("Flywheel/kS", 0.35);
  private LoggedTunableNumber kV = new LoggedTunableNumber("Flywheel/kV", 0.123);
  private LoggedTunableNumber kG = new LoggedTunableNumber("Flywheel/kG", 0);
  private LoggedTunableNumber kP = new LoggedTunableNumber("Flywheel/kP", 0.5);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Flywheel/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Flywheel/kD", 0);
  private LoggedTunableNumber kA = new LoggedTunableNumber("Flywheel/kA", 0);
  private LoggedTunableNumber velocityFilterTimeConstant = new LoggedTunableNumber(
      "Flywheel/velocityFilterTimeConstant", 0.005);

  private double reduction;
  TalonFXConfiguration leaderCfg = new TalonFXConfiguration();
  TalonFXConfiguration followerCfg = new TalonFXConfiguration();
  private Slot0Configs slot0Configs = leaderCfg.Slot0;
  private FeedbackConfigs feedbackConfigs = leaderCfg.Feedback;
  private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private double targetRPM = 0.0;
  private LoggedTunableNumber targetRPMTuning = new LoggedTunableNumber("Flywheel/targetRPM", 0);

  public FlywheelIOTalonFX(int leaderCanId, String leaderCanBus, int followerCanId, String followerCanBus,
      int currentLimitAmps,
      boolean invert,
      boolean brake,
      double reduction,
      boolean followerOpposeLeader) {

    leaderCfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    leaderCfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    leaderCfg.Voltage.PeakReverseVoltage = 0;
    leaderCfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    leaderCfg.CurrentLimits.SupplyCurrentLimitEnable = false;
    leaderCfg.CurrentLimits.StatorCurrentLimitEnable = false;
    leaderCfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0;
    leaderCfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0;

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kG = kG.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();
    slot0Configs.kA = kA.get();

    feedbackConfigs.SensorToMechanismRatio = 1.0;
    feedbackConfigs.RotorToSensorRatio = 1.0;
    feedbackConfigs.VelocityFilterTimeConstant = velocityFilterTimeConstant.get();

    // Same config as leader, only invert may differ
    boolean followerInverted = followerOpposeLeader ? !invert : invert;
    followerCfg.MotorOutput.Inverted = followerInverted ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    followerCfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    followerCfg.Voltage.PeakReverseVoltage = 0;
    followerCfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    followerCfg.CurrentLimits.SupplyCurrentLimitEnable = false;
    followerCfg.CurrentLimits.StatorCurrentLimitEnable = false;
    followerCfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0;
    followerCfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0;
    followerCfg.Slot0.kS = slot0Configs.kS;
    followerCfg.Slot0.kV = slot0Configs.kV;
    followerCfg.Slot0.kG = slot0Configs.kG;
    followerCfg.Slot0.kP = slot0Configs.kP;
    followerCfg.Slot0.kI = slot0Configs.kI;
    followerCfg.Slot0.kD = slot0Configs.kD;
    followerCfg.Slot0.kA = slot0Configs.kA;
    followerCfg.Feedback.SensorToMechanismRatio = feedbackConfigs.SensorToMechanismRatio;
    followerCfg.Feedback.RotorToSensorRatio = feedbackConfigs.RotorToSensorRatio;
    followerCfg.Feedback.VelocityFilterTimeConstant = feedbackConfigs.VelocityFilterTimeConstant;

    leader = new TalonFX(leaderCanId, new CANBus(leaderCanBus));
    follower = new TalonFX(followerCanId, new CANBus(followerCanBus));

    leader.getConfigurator().apply(leaderCfg);
    follower.getConfigurator().apply(followerCfg);

    position = leader.getPosition();
    velocity = leader.getVelocity();
    appliedVoltage = leader.getMotorVoltage();
    supplyCurrent = leader.getSupplyCurrent();
    torqueCurrent = leader.getTorqueCurrent();
    tempCelsius = leader.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        1000.0, position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(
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
    if (kA.hasChanged(0)) {
      slot0Configs.kA = kA.get();
      configChanged = true;
    }
    if (velocityFilterTimeConstant.hasChanged(0)) {
      feedbackConfigs.VelocityFilterTimeConstant = velocityFilterTimeConstant.get();
      configChanged = true;
    }

    if (configChanged) {
      followerCfg.Slot0.kS = slot0Configs.kS;
      followerCfg.Slot0.kV = slot0Configs.kV;
      followerCfg.Slot0.kG = slot0Configs.kG;
      followerCfg.Slot0.kP = slot0Configs.kP;
      followerCfg.Slot0.kI = slot0Configs.kI;
      followerCfg.Slot0.kD = slot0Configs.kD;
      followerCfg.Slot0.kA = slot0Configs.kA;
      followerCfg.Feedback.VelocityFilterTimeConstant = feedbackConfigs.VelocityFilterTimeConstant;
      leader.getConfigurator().apply(leaderCfg);
      follower.getConfigurator().apply(followerCfg);
    }
  }

  @Override
  public void setVoltage(double volts) {
    double output = Math.max(0, volts);
    leader.setControl(voltageRequest.withOutput(output));
    follower.setControl(voltageRequest.withOutput(output));
  }

  @Override
  public void setRPM(double rpm) {
    double targetRPS = (rpm * reduction) / 60.0;
    leader.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    follower.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = rpm;
  }

  public void setRPMTuning() {
    double targetRPS = (targetRPMTuning.get() * reduction) / 60.0;
    leader.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    follower.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = targetRPMTuning.get();
  }

  @Override
  public void stop() {
    leader.stopMotor();
    follower.stopMotor();
  }
}
