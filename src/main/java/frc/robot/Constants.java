// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final Mode currentMode = RobotBase.isReal() ? Mode.MILANO : Mode.SIM;

  public static enum Mode {
    SIM,
    MILANO,
  }

  public static boolean tuningMode = false;

  public static final class FieldConstants {
    public static final double FIELD_LENGTH = 16.54;
    public static final double FIELD_WIDTH = 8.21;

    public static final class Blue {
      public static final double HUMAN_PLAYER_X = 0.378;
      public static final double HUMAN_PLAYER_Y = 0.622;

      public static final double DEPOT_X = 0.303;
      public static final double DEPOT_Y = 6.001;

      public static final double HUB_LEFT_X = 3.499;
      public static final double HUB_LEFT_Y = 4.514;
      public static final double HUB_RIGHT_X = 3.496;
      public static final double HUB_RIGHT_Y = 3.577;
      public static final double HUB_CENTER_X = 3.497;
      public static final double HUB_CENTER_Y = 4.045;

      public static final double CLIMB_LEFT_X = 1.484;
      public static final double CLIMB_LEFT_Y = 4.266;
      public static final double CLIMB_RIGHT_X = 1.484;
      public static final double CLIMB_RIGHT_Y = 3.315;
      public static final double CLIMB_CENTER_X = 1.484;
      public static final double CLIMB_CENTER_Y = 3.790;

      public static final double BUMP_RIGHT_LEFT_X = 3.496;
      public static final double BUMP_RIGHT_LEFT_Y = 3.026;
      public static final double BUMP_RIGHT_RIGHT_X = 3.496;
      public static final double BUMP_RIGHT_RIGHT_Y = 1.918;

      public static final double TRENCH_RIGHT_LEFT_X = 3.600;
      public static final double TRENCH_RIGHT_LEFT_Y = 1.022;
      public static final double TRENCH_RIGHT_RIGHT_X = 3.598;
      public static final double TRENCH_RIGHT_RIGHT_Y = 0.438;

      public static final double TRENCH_LEFT_1_X = 3.461;
      public static final double TRENCH_LEFT_1_Y = 4.925;
      public static final double TRENCH_LEFT_2_X = 3.461;
      public static final double TRENCH_LEFT_2_Y = 6.108;
      public static final double TRENCH_LEFT_3_X = 3.461;
      public static final double TRENCH_LEFT_3_Y = 7.105;
      public static final double TRENCH_LEFT_4_X = 3.461;
      public static final double TRENCH_LEFT_4_Y = 7.684;
    }

    public static final class Red {
      public static final double INTAKE_STATION_X = 17.042;
      public static final double INTAKE_STATION_Y = 7.377;

      public static final double DEPOT_X = 16.290;
      public static final double DEPOT_Y = 2.146;

      public static final double HUB_LEFT_X = 12.847;
      public static final double HUB_LEFT_Y = 3.578;
      public static final double HUB_RIGHT_X = 12.847;
      public static final double HUB_RIGHT_Y = 4.475;
      public static final double HUB_CENTER_X = 12.847;
      public static final double HUB_CENTER_Y = 4.026;

      public static final double CLIMB_LEFT_X = 14.961;
      public static final double CLIMB_LEFT_Y = 4.621;
      public static final double CLIMB_RIGHT_X = 14.960;
      public static final double CLIMB_RIGHT_Y = 3.978;
      public static final double CLIMB_CENTER_X = 14.960;
      public static final double CLIMB_CENTER_Y = 4.299;

      public static final double BUMP_RIGHT_LEFT_X = 12.847;
      public static final double BUMP_RIGHT_LEFT_Y = 5.027;
      public static final double BUMP_RIGHT_RIGHT_X = 12.847;
      public static final double BUMP_RIGHT_RIGHT_Y = 6.083;

      public static final double BUMP_LEFT_LEFT_X = 12.920;
      public static final double BUMP_LEFT_LEFT_Y = 3.160;
      public static final double BUMP_LEFT_RIGHT_X = 12.920;
      public static final double BUMP_LEFT_RIGHT_Y = 2.029;

      public static final double TRENCH_RIGHT_LEFT_X = 12.847;
      public static final double TRENCH_RIGHT_LEFT_Y = 7.198;
      public static final double TRENCH_RIGHT_RIGHT_X = 12.920;
      public static final double TRENCH_RIGHT_RIGHT_Y = 7.581;

      public static final double TRENCH_LEFT_LEFT_X = 12.920;
      public static final double TRENCH_LEFT_LEFT_Y = 0.393;
      public static final double TRENCH_LEFT_RIGHT_X = 12.920;
      public static final double TRENCH_LEFT_RIGHT_Y = 0.938;
    }
  }
}
