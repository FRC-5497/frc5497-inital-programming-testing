// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.fasterxml.jackson.databind.node.DoubleNode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.TimedRobot;

public class Robot extends TimedRobot {
  private final PS4Controller m_controller = new PS4Controller(0);
  private final Drivetrain m_swerve = new Drivetrain();

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
  private final SlewRateLimiter m_xspeedLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter m_yspeedLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter m_rotLimiter = new SlewRateLimiter(3);

  @Override
  public void autonomousPeriodic() {
    driveWithJoystick(false);
    m_swerve.updateOdometry();
  }

  @Override
  public void teleopPeriodic() {
    driveWithJoystick(true);
    handleButtonInputs();
  }

  public void handleButtonInputs(){
    if(m_controller.getShareButton()) m_swerve.updateOdometry();
    if(m_controller.getOptionsButton()) m_swerve.zeroWheels();
  }

  private void driveWithJoystick(boolean fieldRelative) {

    final double xSpeed = applyDeadZone(m_xspeedLimiter.calculate(m_controller.getLeftY()) * Config.Drivetrain.maxSpeed, Config.Controller.minControlThreshold);
    final double ySpeed = applyDeadZone(m_yspeedLimiter.calculate(m_controller.getLeftX()) * Config.Drivetrain.maxSpeed, Config.Controller.minControlThreshold);
    final double rot = applyDeadZone(m_rotLimiter.calculate(m_controller.getRightX()) * Config.Drivetrain.maxAngularSpeed, Config.Controller.minControlThreshold);

    m_swerve.drive(xSpeed, ySpeed, rot, fieldRelative, getPeriod());
  }

  private double applyDeadZone(double input, double threshold){
    return Math.abs(input) < Math.abs(threshold) ? 0 : input;
  }
}
