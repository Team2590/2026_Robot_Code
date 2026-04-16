package frc.robot.subsystems.intake_arm;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.SubsystemConstants;

public class IntakeArmIOTalonFX implements IntakeArmIO {
    private TalonFX leader;
    private LoggedTunableNumber kS =
      new LoggedTunableNumber("IntakeArm/kS", 0.27331);
  private LoggedTunableNumber kV =
      new LoggedTunableNumber("IntakeArm/kV", 9);
  private LoggedTunableNumber kG = new LoggedTunableNumber("IntakeArm/kG", 0);
  private LoggedTunableNumber kP = new LoggedTunableNumber("IntakeArm/kP", 50);
  private LoggedTunableNumber kI = new LoggedTunableNumber("IntakeArm/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("IntakeArm/kD", 0);
  private LoggedTunableNumber cruiseVelocity =
      new LoggedTunableNumber("IntakeArm/cruiseVelocity", 3000);
  private LoggedTunableNumber acceleration = new LoggedTunableNumber("IntakeArm/acceleration", 800);
  private LoggedTunableNumber jerk = new LoggedTunableNumber("IntakeArm/jerk", 1500);
    private TalonFXConfiguration talonFXConfig = new TalonFXConfiguration();
    private Slot0Configs slot0Configs = talonFXConfig.Slot0;
    private MotionMagicConfigs motionMagicConfigs = talonFXConfig.MotionMagic;
    private StatusSignal<Angle> positionRotations;
    private StatusSignal<AngularVelocity> velocityRoPS;
    private StatusSignal<Voltage> appliedVoltage;
    private StatusSignal<Current> supplyCurrent;
    private double reduction;
    private double targetDegrees = 0.0;
  private MotionMagicVoltage request = new MotionMagicVoltage(0);

    public IntakeArmIOTalonFX(
            int canID,
            String canBus,
            int currentLimitAmps,
            boolean invert,
            boolean brake,
            double reduction) {
        leader = new TalonFX(canID, new CANBus(canBus));
        leader.setPosition(0);

        talonFXConfig.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        talonFXConfig.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
        talonFXConfig.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
        talonFXConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        talonFXConfig.Feedback.SensorToMechanismRatio = reduction;

        slot0Configs.kP = kP.get();
        slot0Configs.kD = kD.get();
        slot0Configs.kG = kG.get();
        slot0Configs.kV = kV.get();
        slot0Configs.GravityType = GravityTypeValue.Arm_Cosine;

        motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
        motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
        motionMagicConfigs.MotionMagicJerk = jerk.get();

        leader.getConfigurator().apply(talonFXConfig);

        positionRotations = leader.getPosition();
        velocityRoPS = leader.getVelocity();
        appliedVoltage = leader.getMotorVoltage();
        supplyCurrent = leader.getSupplyCurrent();
        this.reduction = reduction;

        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0, positionRotations, velocityRoPS, appliedVoltage, supplyCurrent);
        leader.optimizeBusUtilization(0, 1);
    }

    @Override
    public void updateInputs(IntakeArmIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(
                positionRotations, velocityRoPS, appliedVoltage, supplyCurrent)
                .isOK();
        // SensorToMechanismRatio is set, so position/velocity are already in mechanism rotations
        inputs.positionDegrees = Units.rotationsToDegrees(positionRotations.getValueAsDouble());
        inputs.velocityDegreesPerSec = Units.rotationsToDegrees(velocityRoPS.getValueAsDouble());
        inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
        inputs.velocityRotationsPerSecond = velocityRoPS.getValueAsDouble() / reduction;
        inputs.targetDegrees = targetDegrees;

    if (DriverStation.isDSAttached() && DriverStation.isEnabled()) {
      if (talonFXConfig.MotorOutput.NeutralMode != NeutralModeValue.Brake) {
        talonFXConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        leader.getConfigurator().apply(talonFXConfig);
      }
    } else {
      if (talonFXConfig.MotorOutput.NeutralMode != NeutralModeValue.Coast) {
        talonFXConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        leader.getConfigurator().apply(talonFXConfig);
      }
    }

        updateTunableNumbers();
    }

    public void updateTunableNumbers() {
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

    if (kG.hasChanged(0)) {
        slot0Configs.kG = kG.get();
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
      leader.getConfigurator().apply(talonFXConfig);
    }
  }

    @Override
    public void setPosition(double positionDegrees) {
        leader.setControl(request.withPosition(Units.degreesToRotations(positionDegrees)));
        targetDegrees = positionDegrees;
    }

    @Override
    public void stop() {
        leader.stopMotor();
    }

    @Override
    public void resetRotationCount() {
        leader.setPosition(0);
    }

    @Override
    public void setVoltage(double volts) {
        leader.setControl(new VoltageOut(volts));
    }
}
