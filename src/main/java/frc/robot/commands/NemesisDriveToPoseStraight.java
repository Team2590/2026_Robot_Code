package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AlignmentLogger;
import java.util.function.Supplier;

public class NemesisDriveToPoseStraight extends Command {
    private final Drive drive;
    private final Supplier<Pose2d> targetPoseSupplier;
    private final ProfiledPIDController xController;
    private final ProfiledPIDController yController;
    private final ProfiledPIDController thetaController;
    private Command currentPathfindingCommand = null;
    private Pose2d lastTargetPose = null;
    private final String prefix = "NemesisDriveToPoseStraight";

    public NemesisDriveToPoseStraight(Drive drive, Supplier<Pose2d> targetPoseSupplier) {
        this.drive = drive;
        this.targetPoseSupplier = targetPoseSupplier;

        var constraints = new TrapezoidProfile.Constraints(
                SubsystemConstants.DriveToPoseStraight.maxVelocityMPS,
                SubsystemConstants.DriveToPoseStraight.maxVelocityMPS * 3.0);

        var thetaConstraints = new TrapezoidProfile.Constraints(
                SubsystemConstants.DriveToPoseStraight.maxAngularVelocityRadPerSec,
                SubsystemConstants.DriveToPoseStraight.maxAngularVelocityRadPerSec * 3.0);

        this.xController = new ProfiledPIDController(
                SubsystemConstants.DriveToPoseStraight.XController.kP, 0, SubsystemConstants.DriveToPoseStraight.XController.kD,
                constraints);
        this.yController = new ProfiledPIDController(
                SubsystemConstants.DriveToPoseStraight.YController.kP, 0, SubsystemConstants.DriveToPoseStraight.YController.kD,
                constraints);
        this.thetaController = new ProfiledPIDController(
                SubsystemConstants.DriveToPoseStraight.ThetaController.kP, 0, SubsystemConstants.DriveToPoseStraight.ThetaController.kD,
                thetaConstraints);

        this.thetaController.enableContinuousInput(-Math.PI, Math.PI);
        this.xController.setTolerance(SubsystemConstants.DriveToPoseStraight.XController.tolerance);
        this.yController.setTolerance(SubsystemConstants.DriveToPoseStraight.YController.tolerance);
        this.thetaController.setTolerance(SubsystemConstants.DriveToPoseStraight.ThetaController.tolerance);

        addRequirements(drive);
    }

    @Override
    public void initialize() {
        var currentPose = drive.getPose();
        xController.reset(currentPose.getX(), drive.getChassisSpeeds().vxMetersPerSecond);
        yController.reset(currentPose.getY(), drive.getChassisSpeeds().vyMetersPerSecond);
        thetaController.reset(currentPose.getRotation().getRadians(), drive.getChassisSpeeds().omegaRadiansPerSecond);
        currentPathfindingCommand = null;
        lastTargetPose = null;
    }

    @Override
    public void execute() {
        Pose2d targetPose = targetPoseSupplier.get();
        Pose2d currentPose = drive.getPose();
        if (targetPose == null) {
            drive.stop();
            return;
        }

        double dist = currentPose.getTranslation().getDistance(targetPose.getTranslation());
        boolean shouldPathFind = dist > 0.5 && AutoBuilder.isConfigured();

        if (shouldPathFind) {
            if (currentPathfindingCommand == null ||
                    (lastTargetPose != null
                            && lastTargetPose.getTranslation().getDistance(targetPose.getTranslation()) > 0.5)
                    ||
                    currentPathfindingCommand.isFinished()) {

                if (currentPathfindingCommand != null)
                    currentPathfindingCommand.end(true);

                PathConstraints pathConstraints = new PathConstraints(
                        SubsystemConstants.DriveToPoseStraight.maxVelocityMPS,
                        SubsystemConstants.DriveToPoseStraight.maxVelocityMPS * 1.5,
                        SubsystemConstants.DriveToPoseStraight.maxAngularVelocityRadPerSec,
                        SubsystemConstants.DriveToPoseStraight.maxAngularVelocityRadPerSec * 1.5);

                currentPathfindingCommand = AutoBuilder.pathfindToPose(targetPose, pathConstraints, 0.0);
                currentPathfindingCommand.initialize();
                lastTargetPose = targetPose;
            }
            currentPathfindingCommand.execute();
            if (!currentPathfindingCommand.isFinished())
                return;
            currentPathfindingCommand.end(false);
            currentPathfindingCommand = null;
        } else {
            if (currentPathfindingCommand != null) {
                currentPathfindingCommand.end(true);
                currentPathfindingCommand = null;
            }
        }

        double xOutput = xController.calculate(currentPose.getX(), targetPose.getX());
        double yOutput = yController.calculate(currentPose.getY(), targetPose.getY());
        double thetaOutput = thetaController.calculate(currentPose.getRotation().getRadians(),
                targetPose.getRotation().getRadians());

        if (xController.atGoal() && yController.atGoal() && thetaController.atGoal()) {
            xOutput = 0;
            yOutput = 0;
            thetaOutput = 0;
        } else {
            double minLinearVel = 0.15;
            double minAngularVel = 0.3;
            if (Math.abs(xOutput) > 0.01 && Math.abs(xOutput) < minLinearVel)
                xOutput = Math.copySign(minLinearVel, xOutput);
            if (Math.abs(yOutput) > 0.01 && Math.abs(yOutput) < minLinearVel)
                yOutput = Math.copySign(minLinearVel, yOutput);
            if (Math.abs(thetaOutput) > 0.01 && Math.abs(thetaOutput) < minAngularVel)
                thetaOutput = Math.copySign(minAngularVel, thetaOutput);
        }

        drive.runVelocity(
                ChassisSpeeds.fromFieldRelativeSpeeds(xOutput, yOutput, thetaOutput, currentPose.getRotation()));
        AlignmentLogger.logAlignmentData(prefix, currentPose, targetPose);
    }

    @Override
    public boolean isFinished() {
        Pose2d targetPose = targetPoseSupplier.get();
        if (targetPose == null)
            return true;
        return AlignmentLogger.checkAlignmentTolerances(drive.getPose(), targetPose).fullyAligned();
    }

    @Override
    public void end(boolean interrupted) {
        if (currentPathfindingCommand != null)
            currentPathfindingCommand.end(interrupted);
        drive.stop();
    }
}
