package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.swerve.GoToClimbPoseLeft;
import frc.robot.commands.swerve.GoToClimbPoseRight;
import frc.robot.commands.swerve.odometry.ResetOdometryBlue;
import frc.robot.commands.swerve.odometry.ResetOdometryRed;
import frc.robot.subsystems.climber.ClimberSubsystem;
import frc.robot.subsystems.hopper.kicker.KickerSubsystem;
import frc.robot.subsystems.hopper.spindexer.SpindexerSubsystem;
import frc.robot.subsystems.intake.extensor.ExtensorSubsystem;
import frc.robot.subsystems.intake.roller.RollerSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class NamedCommandsRegistery {
  SwerveSubsystem drive;
  
  public NamedCommandsRegistery(
      SwerveSubsystem drive) {
    this.drive = drive;
  
  }

  public void registerAllAutoCommands() {
    this.registerGoToPoseCommands();
    this.registerResetOdometryCommands();
 
  }

  private void registerGoToPoseCommands() {
    NamedCommands.registerCommand(
        "Go To Climb Left Pose",
        new GoToClimbPoseLeft(drive)
            .alongWith(Commands.runOnce(() -> drive.setPoseEstimatorToClimbOnAuto(false)))
            .finallyDo(() -> drive.setAutoPoseEstimatorToDefault()));
    NamedCommands.registerCommand(
        "Go To Climb Right Pose",
        new GoToClimbPoseRight(drive)
            .alongWith(Commands.runOnce(() -> drive.setPoseEstimatorToClimbOnAuto(true)))
            .finallyDo(() -> drive.setAutoPoseEstimatorToDefault()));
    NamedCommands.registerCommand(
        "Set Drive Modules Coast", Commands.runOnce(() -> drive.configureDriveMode(false)));
    NamedCommands.registerCommand(
        "Set Drive Modules Brake", Commands.runOnce(() -> drive.configureDriveMode(true)));
  }

  private void registerResetOdometryCommands() {
    NamedCommands.registerCommand(
        "Reset Odometry Alliance",
        DriverStation.getAlliance().isPresent()
            ? (DriverStation.getAlliance().get() == Alliance.Blue
                ? new ResetOdometryBlue(drive)
                : new ResetOdometryRed(drive))
            : new ResetOdometryRed(drive));
  }

 
  
}
