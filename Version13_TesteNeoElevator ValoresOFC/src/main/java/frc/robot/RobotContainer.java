// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.Controle;
import frc.robot.Constants.ElevatorState;
import frc.robot.Constants.ModeElevator;
import frc.robot.Constants.PivoState;
import frc.robot.commands.CancelElevator;
import frc.robot.commands.moveElevatorCommand;
import frc.robot.commands.moveElevatorCommandManual;
import frc.robot.commands.Manipulator.SetMechanismState;
import subsystems.ElevatorSystem;

public class RobotContainer {
  public final static ElevatorSystem elevatorSystem = new ElevatorSystem();

  CommandXboxController joymanual = new CommandXboxController(Controle.joyManual);
  
  
  public RobotContainer() {

    configureBindings();
    defaultcommands();
    
  }

  private void configureBindings() {
    joymanual.axisMagnitudeGreaterThan(1,0.1).whileTrue(new moveElevatorCommandManual(joymanual, elevatorSystem)).onFalse(new CancelElevator(elevatorSystem));

    joymanual.button(5).onTrue(new SetMechanismState(ElevatorState.CORAL).andThen(new SetMechanismState(ModeElevator.AUTOMATIC).andThen(new moveElevatorCommand(elevatorSystem))));
    joymanual.button(1).onTrue(new SetMechanismState(ElevatorState.L1).andThen(new SetMechanismState(ModeElevator.AUTOMATIC).andThen(new moveElevatorCommand(elevatorSystem))));
    joymanual.button(2).onTrue(new SetMechanismState(ElevatorState.L2).andThen(new SetMechanismState(ModeElevator.AUTOMATIC).andThen(new moveElevatorCommand(elevatorSystem))));
    joymanual.button(4).onTrue(new SetMechanismState(ElevatorState.L3).andThen(new SetMechanismState(ModeElevator.AUTOMATIC).andThen(new moveElevatorCommand(elevatorSystem))));
    joymanual.button(3).onTrue(new SetMechanismState(ElevatorState.L4).andThen(new SetMechanismState(ModeElevator.AUTOMATIC).andThen(new moveElevatorCommand(elevatorSystem))));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }

  private void defaultcommands(){
    // elevatorSystem.setDefaultCommand(new moveElevatorCommandManual(joymanual, elevatorSystem));
  }
}
