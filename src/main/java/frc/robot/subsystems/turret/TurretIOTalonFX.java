package frc.robot.subsystems.turret;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogPotentiometer;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.SubsystemConstants;
import frc.robot.util.LoggedTunableNumber;

public class TurretIOTalonFX implements TurretIO {
  private static final InterpolatingDoubleTreeMap springCompensationVoltsMap = new InterpolatingDoubleTreeMap();

  static {
    double minDeg = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
    double maxDeg = SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;
    springCompensationVoltsMap.put(0.0, 0.0);
    springCompensationVoltsMap.put(30.0, 0.1);
    springCompensationVoltsMap.put(60.0, 0.2);
    springCompensationVoltsMap.put(90.0, 0.2);
    springCompensationVoltsMap.put(120.0, 0.3);
    springCompensationVoltsMap.put(-30.0, 0.0);
    springCompensationVoltsMap.put(-60.0, -0.2);
    springCompensationVoltsMap.put(-90.0, -0.2);
    springCompensationVoltsMap.put(-120.0, -0.3);
    springCompensationVoltsMap.put(-150.0, -0.3);
    springCompensationVoltsMap.put(-180.0, -0.3);
    springCompensationVoltsMap.put(-210.0, -0.3);
    springCompensationVoltsMap.put(-250.0, -0.3);
  }

  public static double springCompensationVolts(double turretAngleDegrees) {
    return springCompensationVoltsMap.get(turretAngleDegrees);
  }

  private final TalonFX talon;
  private final TalonFXConfiguration cfg;
  private double reduction;
  private StatusSignal<Angle> position;
  private StatusSignal<Temperature> tempCelsius;
  private double targetDegrees;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private LoggedTunableNumber kS = new LoggedTunableNumber("Turret/kS", 0.2);
  private LoggedTunableNumber kV = new LoggedTunableNumber("Turret/kV", 0.12);
  private LoggedTunableNumber kP = new LoggedTunableNumber("Turret/kP", 8);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Turret/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Turret/kD", 0);
  private LoggedTunableNumber cruiseVelocity = new LoggedTunableNumber("Turret/cruiseVelocity", 400);
  private LoggedTunableNumber acceleration = new LoggedTunableNumber("Turret/acceleration", 300);
  private LoggedTunableNumber jerk = new LoggedTunableNumber("Turret/jerk", 1500);
  private Slot0Configs slot0Configs;
  private MotionMagicConfigs motionMagicConfigs;
  private final AnalogPotentiometer potentiometer;
  private LoggedTunableNumber turretSetpoint = new LoggedTunableNumber("Turret/setpoint", 0);
  private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0);

  public TurretIOTalonFX(
      int canId,
      String canBus,
      int currentLimitAmps,
      int statorLimitAmps,
      boolean invert,
      boolean brake,
      double reduction,
      boolean initializeWithPotentiometer,
      int potentiometerChannel,
      double potentiometerFullRangeDegrees,
      double potentiometerOffsetDegrees) {
    talon = new TalonFX(canId, canBus);
    cfg = new TalonFXConfiguration();
    slot0Configs = cfg.Slot0;
    motionMagicConfigs = cfg.MotionMagic;

    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = statorLimitAmps;
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;
    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;
    // cfg.MotorOutput.PeakForwardDutyCycle = 0.2;
    // cfg.MotorOutput.PeakReverseDutyCycle = -0.2;

    // cfg.Voltage.PeakForwardVoltage = 0.5;
    // cfg.Voltage.PeakReverseVoltage = -0.5;

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();

    motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
    motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
    motionMagicConfigs.MotionMagicJerk = jerk.get();

    talon.getConfigurator().apply(cfg);
    potentiometer = new AnalogPotentiometer(potentiometerChannel, potentiometerFullRangeDegrees, potentiometerOffsetDegrees);
    if (initializeWithPotentiometer) {
      talon.setPosition(Units.degreesToRotations(potentiometer.get() * reduction));
    } else {
      talon.setPosition(0);
    };

    position = talon.getPosition();
    velocity = talon.getVelocity();
    appliedVoltage = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    tempCelsius = talon.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent, tempCelsius
    );
    talon.optimizeBusUtilization(0, 1);
  }

  public void updateInputs(TurretIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, supplyCurrent)
        .isOK();
    inputs.positionDegrees = Units.rotationsToDegrees(position.getValueAsDouble()) / reduction;
    inputs.velocityDegreesPerSec = Units.rotationsToDegrees(velocity.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.targetDegrees = this.targetDegrees;
    inputs.velocityRotationsPerSec = velocity.getValueAsDouble() / reduction;
    inputs.tempCelsius = tempCelsius.getValueAsDouble();

    inputs.potentiometerConnected = true;
    inputs.potentiometerPositionDegrees = potentiometer.get();

    if (DriverStation.isDSAttached() && DriverStation.isEnabled()) {
      if(cfg.MotorOutput.NeutralMode != NeutralModeValue.Brake){
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        talon.getConfigurator().apply(cfg);
      }
    } else {
      if(cfg.MotorOutput.NeutralMode != NeutralModeValue.Coast){
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        talon.getConfigurator().apply(cfg);
      }
    }
    
    updateTunableNumbers();
  }

  private void updateTunableNumbers() {
    if (!SubsystemConstants.tuningMode) {
      return;
    }

    boolean configChanged = false;

    if (kS.hasChanged(0)) {
      slot0Configs.kS = kS.get();
      configChanged = true;
    }

    if (kV.hasChanged(0)) {
      slot0Configs.kV = kV.get();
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

    if (cruiseVelocity.hasChanged(0)) {
      motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
      configChanged = true;
    }

    if (acceleration.hasChanged(0)) {
      motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
      configChanged = true;
    }

    if (jerk.hasChanged(0)) {
      motionMagicConfigs.MotionMagicJerk = jerk.get();
      configChanged = true;
    }

    if (configChanged) {
      talon.getConfigurator().apply(cfg);
    }
  }

  @Override
  public void stop() {
    talon.set(0);
  }

  @Override
  public void resetRotationCount() {
    talon.setPosition(0);
  }

  @Override
  public void setPositionDegrees(double positionDegrees, double velocityDegreesPerSec) {
    double angleDeg = Units.rotationsToDegrees(position.getValueAsDouble()) / reduction;
    double velocityMotorRps = Units.degreesToRotations(velocityDegreesPerSec) * reduction;
    double velocityFFVolts = kV.get() * velocityMotorRps;
    talon.setControl(
        motionMagicRequest
            .withPosition(Units.degreesToRotations(positionDegrees) * reduction)
            .withFeedForward(springCompensationVolts(angleDeg) + velocityFFVolts));
    this.targetDegrees = positionDegrees;
  }

  @Override
  public void setPositionDegreesTuning() {
    double angleDeg = Units.rotationsToDegrees(position.getValueAsDouble()) / reduction;
    talon.setControl(
        motionMagicRequest
            .withPosition(Units.degreesToRotations(turretSetpoint.get()) * reduction)
            .withFeedForward(springCompensationVolts(angleDeg)));
    this.targetDegrees = turretSetpoint.get();
  }

  @Override
  public void resetPositionDegreesAbsolute(double positionDegrees) {
    talon.setPosition(Units.degreesToRotations(positionDegrees) * reduction);
  }

  public void setVoltage(double voltage) {
    talon.setVoltage(voltage);
  }
}
