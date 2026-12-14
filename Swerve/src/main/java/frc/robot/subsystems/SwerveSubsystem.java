// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;



import frc.robot.Constants;

import java.io.File;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Filesystem;
import swervelib.parser.SwerveParser;
import swervelib.SwerveDrive;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveSubsystem extends SubsystemBase {
  // Evita o poste da torre do REBUILT em (1,07 m, 4,04 m).
  public static final Pose2d STARTING_POSE = new Pose2d(1.0, 2.0, Rotation2d.kZero);

  private final File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(),"swerve");
  private final SwerveDrive swerveDrive;
  public SwerveSubsystem() {
    if (RobotBase.isSimulation()) {
      System.out.println("Simulação de funcionamento");

      SmartDashboard.putString("Swerve/ambiente", "Simulação");

      SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

    } else {
      System.out.println("Deploy em robo Fisico");

      SmartDashboard.putString("Swerve/ambiente", "RoboFisico");

      SwerveDriveTelemetry.verbosity = TelemetryVerbosity.POSE;
    }
    try {
      swerveDrive = new SwerveParser(swerveJsonDirectory)
          .createSwerveDrive(Constants.SwerveConstants.maxSpeed, STARTING_POSE);
    } catch (Exception e)
    {
      throw new RuntimeException(e);
    }
  }

  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    Pose2d pose = swerveDrive.getPose();

    ChassisSpeeds speeds = swerveDrive.getRobotVelocity();

    //posição X
    SmartDashboard.putNumber("Swerve/posicao x", pose.getX());

    // posição Y
    SmartDashboard.putNumber("Swerve/posicao y", pose.getY());

    // orientação
    SmartDashboard.putNumber("Swerve/orientacao", pose.getRotation().getDegrees());

    // Vx
    SmartDashboard.putNumber(("Swerve/Vx"), speeds.vxMetersPerSecond);

    // Vy
    SmartDashboard.putNumber("Swerve/Vy", speeds.vyMetersPerSecond);

    // Velocidade angular
    SmartDashboard.putNumber("Swerve/Velocidade Angular", speeds.omegaRadiansPerSecond);

    // Giroscópio
    SmartDashboard.putNumber("Swerve/Gyro", swerveDrive.getYaw().getDegrees());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
    SwerveModuleState[] states = swerveDrive.getStates();

    for (int i = 0; i < states.length; i++) {
      SmartDashboard.putNumber("Modulos/Modulo " + i + "/Angulo",
      states[i].angle.getDegrees()
      );

      SmartDashboard.putNumber("Modulos/Modulo " + i + "/Velocidade",
      states[i].speedMetersPerSecond);
    }
  }

  public SwerveDrive getSwerveDrive() {
    // TODO Auto-generated method stub
    return swerveDrive;
  }

  public Command driveFieldOriented(ChassisSpeeds velocity) {
    return runEnd(
      () -> swerveDrive.driveFieldOriented(velocity),
      this::stop
    );
  }
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return runEnd(
      () -> swerveDrive.driveFieldOriented(velocity.get()),
    this::stop);
  }
  public Command zeroGyro(){
    return runOnce(() -> {
      swerveDrive.zeroGyro();
    }
    );
  }
  public Command lockpose() {
    return run(() -> {
      swerveDrive.lockPose();
    }
    );
  }
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }
  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }
  public void stop() {
    swerveDrive.drive(new ChassisSpeeds());
  }
  public Command driveRobotOriented(
    Supplier<ChassisSpeeds> velocity
  ) {
    return runEnd(() -> swerveDrive.drive(velocity.get()), this::stop);
  }
}
