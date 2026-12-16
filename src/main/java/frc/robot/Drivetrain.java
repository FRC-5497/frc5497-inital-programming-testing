// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.AnalogGyro;

/** Represents a swerve drive style drivetrain. */
public class Drivetrain {
  private final SwerveModule m_frontLeft = new SwerveModule(Config.CanID.DriveMotor.topLeft, Config.CanID.RotationMotor.topLeft);
  private final SwerveModule m_frontRight = new SwerveModule(Config.CanID.DriveMotor.topRight, Config.CanID.RotationMotor.topRight);
  private final SwerveModule m_backLeft = new SwerveModule(Config.CanID.DriveMotor.bottomLeft, Config.CanID.RotationMotor.bottomLeft);
  private final SwerveModule m_backRight = new SwerveModule(Config.CanID.DriveMotor.bottomRight, Config.CanID.RotationMotor.bottomRight);

  private final AnalogGyro m_gyro = new AnalogGyro(0);

  private final SwerveDriveKinematics m_kinematics =new SwerveDriveKinematics(Config.Drivetrain.ModuleLocation.topLeft, Config.Drivetrain.ModuleLocation.topRight, Config.Drivetrain.ModuleLocation.bottomLeft, Config.Drivetrain.ModuleLocation.bottomRight);

  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          m_kinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_backLeft.getPosition(),
            m_backRight.getPosition()
          });

  public Drivetrain() {
    m_gyro.reset();
  }

  public void zeroWheels(){
    m_frontLeft.zeroWheel();
    m_frontRight.zeroWheel();
    m_backLeft.zeroWheel();
    m_backRight.zeroWheel();
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
    var swerveModuleStates =
        m_kinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(
                fieldRelative
                    ? ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, rot, m_gyro.getRotation2d())
                    : new ChassisSpeeds(xSpeed, ySpeed, rot),
                periodSeconds));
  SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, Config.Drivetrain.maxSpeed);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_backLeft.setDesiredState(swerveModuleStates[2]);
    m_backRight.setDesiredState(swerveModuleStates[3]);
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    m_odometry.update(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_backLeft.getPosition(),
          m_backRight.getPosition()
        });
  }
}
