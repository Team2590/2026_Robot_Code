package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake_arm.IntakeArmIO;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.LoggedTunableNumber;

public class Shoot extends Command {
    public static LoggedTunableNumber maxVelocityScaler = new LoggedTunableNumber(
      "Drive/maxVelocityScaler", 1.0);
    private static final double INTAKE_JIGGLE_DEGREES = 3.0;
    private static final double INTAKE_JIGGLE_PERIOD_SEC = 0.6;
    private static final double INTAKE_JIGGLE_SPEED_MPS = 0.05;
    private static final double INTAKE_JIGGLE_DEPLOY_TOLERANCE_DEG = 5.0;
    private final Timer jiggleTimer = new Timer();

    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder(), RobotState.getHood());
    }

    @Override
    public void initialize() {
        jiggleTimer.restart();
    }

    @Override
    public void execute() {
        RobotState.getHood().setPositionDegrees(RobotState.getShootWhileMoveOutputs().hoodPositionDegrees);
        if (!RobotState.getTurret().atTarget() || !RobotState.getHood().atTarget()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            Drive.setMaxVelocityScaler(1);
        } else if ((RobotZone.getZone().equals(Zones.ALLIANCE) && AllianceShiftUtil.getShiftInfo().hubActive()) || (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST))) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
            Drive.setMaxVelocityScaler(maxVelocityScaler.get());
        } else {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            Drive.setMaxVelocityScaler(1);
        }

        jiggleIntakeWhenStopped();
    }

    private void jiggleIntakeWhenStopped() {
        ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
        double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        if (speed > INTAKE_JIGGLE_SPEED_MPS) {
            return;
        }

        double phase = (jiggleTimer.get() % INTAKE_JIGGLE_PERIOD_SEC) / INTAKE_JIGGLE_PERIOD_SEC;
        double offset = phase < 0.5 ? INTAKE_JIGGLE_DEGREES : -INTAKE_JIGGLE_DEGREES;

        jiggleArm(
            RobotState.getIntakeArm().intakeArmIO0,
            RobotState.getIntakeArm().getIntakeArm0TargetDegrees(),
            SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS,
            offset);
        jiggleArm(
            RobotState.getIntakeArm().intakeArmIO1,
            RobotState.getIntakeArm().getIntakeArm1TargetDegrees(),
            SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_DOWN_POS,
            offset);
    }

    private void jiggleArm(
        IntakeArmIO armIO,
        double targetDegrees,
        double deployDegrees,
        double offsetDegrees) {
        if (Math.abs(targetDegrees - deployDegrees) > INTAKE_JIGGLE_DEPLOY_TOLERANCE_DEG) {
            return;
        }
        armIO.setPosition(targetDegrees + offsetDegrees);
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
        RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
        jiggleTimer.stop();
    }
}
