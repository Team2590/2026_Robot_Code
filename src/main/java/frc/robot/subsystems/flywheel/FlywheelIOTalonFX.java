package frc.robot.subsystems.flywheel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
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

  private LoggedTunableNumber kS =
      new LoggedTunableNumber("Flywheel/kS", 0);
  private LoggedTunableNumber kV =
      new LoggedTunableNumber("Flywheel/kV", 0);
  private LoggedTunableNumber kG = new LoggedTunableNumber("Flywheel/kG", 0);
  private LoggedTunableNumber kP = new LoggedTunableNumber("Flywheel/kP", 10);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Flywheel/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Flywheel/kD", 0);

  private double reduction;
  TalonFXConfiguration cfg = new TalonFXConfiguration();
  private Slot0Configs slot0Configs = cfg.Slot0;
  private FeedbackConfigs feedbackConfigs = cfg.Feedback;
  private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);
  private double targetRPM = 0.0;
  private LoggedTunableNumber targetRPMTuning = new LoggedTunableNumber("Flywheel/targetRPM", 0); 

  public FlywheelIOTalonFX(int leaderCanId, String leaderCanBus, int followerCanId, String followerCanBus,
      int currentLimitAmps,
      boolean invert,
      boolean brake,
      double reduction, boolean followerOpposeLeader) {
    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = false;
    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    leader = new TalonFX(leaderCanId, new CANBus(leaderCanBus));
    follower = new TalonFX(followerCanId, new CANBus(followerCanBus));

    follower.setControl(
        new Follower(leaderCanId, followerOpposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kG = kG.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();

    // Configure feedback: TalonFX sees motor shaft, mechanism is output shaft
    // Since reduction is applied in software, keep ratios at 1.0
    feedbackConfigs.SensorToMechanismRatio = 1.0;
    feedbackConfigs.RotorToSensorRatio = 1.0;
    // Set velocity filter time constant for smooth velocity measurements
    // 0.1s provides good balance between noise reduction and responsiveness
    feedbackConfigs.VelocityFilterTimeConstant = 0.1;

  leader.getConfigurator().apply(cfg);
  follower.getConfigurator().apply(cfg);

    position = leader.getPosition();
    velocity = leader.getVelocity();
    appliedVoltage = leader.getMotorVoltage();
    supplyCurrent = leader.getSupplyCurrent();
    torqueCurrent = leader.getTorqueCurrent();
    tempCelsius = leader.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);
    leader.optimizeBusUtilization(0, 1);
    follower.optimizeBusUtilization(0, 1);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius)
            .isOK();
    inputs.velocityRPM = (velocity.getValueAsDouble() / reduction)*60;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
    inputs.targetRPM = targetRPM;
    updateTunableNumbers();
  }

   private void updateTunableNumbers() {
    if (kP.hasChanged(0)) {
      slot0Configs.kP = kP.get();
      leader.getConfigurator().apply(cfg);
      follower.getConfigurator().apply(cfg);
    }

    if (kD.hasChanged(0)) {
      slot0Configs.kD = kD.get();
      leader.getConfigurator().apply(cfg);
      follower.getConfigurator().apply(cfg);
    }
  }

  public void setRPM(double rpm){
    double targetRPS = (rpm * reduction) / 60.0;
    leader.setControl(velocityVoltageRequest.withVelocity(targetRPS));
    targetRPM = rpm;
  }

  public void setRPMTuning() {
    double targetRPS = (targetRPMTuning.get() * reduction) / 60.0;
    leader.setControl(velocityVoltageRequest.withVelocity(targetRPS));
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }
}