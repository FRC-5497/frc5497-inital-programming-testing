package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;

public class Config {
    public static class Controller{
        public static final double minControlThreshold = 0.15; // prevents stick drift
    }
    public static class Drivetrain{
        public static final double maxSpeed = 3.0; // meters / sec
        public static final double maxAngularSpeed = Math.PI; // 1/2 rotation per second (in radins)

        public static final double wheelRadius = 0.0792; // meters
        public static final int encoderResolution = 4096;

        public static class ModuleLocation{
            public static final Translation2d topLeft = new Translation2d(0.381, 0.381);
            public static final Translation2d topRight = new Translation2d(0.381, -0.381);
            public static final Translation2d bottomLeft = new Translation2d(-0.381, 0.381);
            public static final Translation2d bottomRight =new Translation2d(-0.381, -0.381);
        }
    }
    public static class CanID{
	// double check all can id's before testing
        public static final int navX3 = 1;
        public static class DriveMotor{
                public static final int topLeft = 2; // Assigns IDs for the drive motors
                public static final int topRight = 3;
                public static final int bottomLeft = 4;
                public static final int bottomRight = 5;
        }
        public static class RotationMotor{
                public static final int topLeft = 6; // Assigns IDs for the rotation motors
                public static final int topRight = 7;
                public static final int bottomLeft = 8;
                public static final int bottomRight = 9;
        }
    }
}