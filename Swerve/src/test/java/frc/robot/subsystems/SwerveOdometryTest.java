package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.Test;

class SwerveOdometryTest {
  @Test
  void tracksMotion() {
    assertTrue(HAL.initialize(500, 0));
    var subsystem = new SwerveSubsystem();
    var drive = subsystem.getSwerveDrive();
    // No teste, cada atualização avança também a física do MapleSim em 20 ms.
    drive.stopOdometryThread();
    SimHooks.pauseTiming();
    try {
      int segment = 0;
      for (var speeds : new ChassisSpeeds[] {
          new ChassisSpeeds(1, 0, 0), new ChassisSpeeds(0, 1, 0),
          new ChassisSpeeds(0, 0, 1), new ChassisSpeeds(1, 0, 0.6), new ChassisSpeeds()}) {
        for (int i = 0; i < 75; i++) {
          drive.drive(speeds);
          SimHooks.stepTiming(0.02);
          drive.updateOdometry();
        }
        var estimate = subsystem.getPose();
        var actual = drive.getSimulationDriveTrainPose().orElseThrow();
        double meters = estimate.getTranslation().getDistance(actual.getTranslation());
        double degrees = estimate.getRotation().minus(actual.getRotation()).getDegrees();
        assertEquals(0, meters, 0.10, "Erro de posição no trecho " + segment);
        assertEquals(0, degrees, 5, "Erro angular no trecho " + segment);
        if (segment == 0) assertTrue(actual.getX() > SwerveSubsystem.STARTING_POSE.getX() + 1);
        if (segment == 1) assertTrue(actual.getY() > SwerveSubsystem.STARTING_POSE.getY() + 1);
        if (segment == 2) assertTrue(actual.getRotation().getDegrees() > 60);
        segment++;
      }
      var reset = new Pose2d(2, 2, Rotation2d.fromDegrees(90));
      subsystem.resetOdometry(reset);
      SimHooks.stepTiming(0.02);
      drive.updateOdometry();
      assertEquals(2, subsystem.getPose().getX(), 0.02);
      assertEquals(2, subsystem.getPose().getY(), 0.02);
      assertEquals(90, subsystem.getPose().getRotation().getDegrees(), 1);
    } finally {
      SimHooks.resumeTiming();
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(subsystem);
      // YAGSL 2026.4.1 tenta fechar uma IMU física nula em drive.close() na simulação.
      for (var module : drive.getModules()) module.close();
    }
  }
}
