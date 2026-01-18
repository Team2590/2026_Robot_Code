package frc.robot.auto;

import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;

import java.util.function.Supplier;
import edu.wpi.first.math.geometry.Pose2d;

public class NemesisAutoBuilder {

    private final TaskPlanner planner;

    public NemesisAutoBuilder(java.util.function.Supplier<java.util.List<GameObject>> detectionSupplier,
            Supplier<Pose2d> poseSupplier) {
        this(detectionSupplier, poseSupplier,
                new PathConstraints(4.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720)));
    }

    public NemesisAutoBuilder(java.util.function.Supplier<java.util.List<GameObject>> detectionSupplier,
            Supplier<Pose2d> poseSupplier,
            PathConstraints pathConstraints) {
        this.planner = new TaskPlanner(detectionSupplier, poseSupplier, pathConstraints);
    }

    public NemesisAutoBuilder setDepotLocation(double x, double y) {
        planner.setDepotLocation(new Translation2d(x, y));
        return this;
    }

    public NemesisAutoBuilder setScoringLocation(double x, double y) {
        planner.setScoringLocation(new Translation2d(x, y));
        return this;
    }

    public NemesisAutoBuilder setClimbLocation(double x, double y) {
        planner.setClimbLocation(new Translation2d(x, y));
        return this;
    }

    public Command dynamicScoreAndClimb() {
        return planner.dynamicScoreAndClimb();
    }

    public Command driveTo(double x, double y, double headingDegrees) {
        return planner.driveToCommand(new Pose2d(x, y, Rotation2d.fromDegrees(headingDegrees)));
    }

    public Command driveAndPickup(double x, double y, double headingDegrees) {
        return planner.driveWithOpportunisticPickup(new Pose2d(x, y, Rotation2d.fromDegrees(headingDegrees)));
    }

    public TaskPlanner getPlanner() {
        return planner;
    }
}
