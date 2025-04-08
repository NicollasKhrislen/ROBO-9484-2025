package frc.robot.commands;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ElevatorState;
import frc.robot.Constants.ModeElevator;
import frc.robot.commands.Manipulator.SetMechanismState;
import subsystems.ElevatorSystem;
import com.revrobotics.spark.ClosedLoopSlot;


public class moveElevatorCommand extends Command
{
    private ElevatorSystem elevatorSubsystem;

    public moveElevatorCommand(ElevatorSystem elevatorSubsystem)
    {
        this.elevatorSubsystem = elevatorSubsystem;
        addRequirements(elevatorSubsystem);
    }

    @Override
    public void execute()
    {
        // double currentPosition = elevatorSubsystem.getElevatorEncoderPosition();

        // // Cálculo do Feedforward para compensar gravidade
        // double feedforwardOutput = elevatorSubsystem.feedforward.calculate(elevatorSubsystem.elevatorEncoder.getVelocity());

        // // Cálculo do PID para atingir a posição alvo
        // double pidOutput = elevatorSubsystem.pidController.calculate(currentPosition, elevatorSubsystem.stateElevator.position);

        // // Define a voltagem do motor combinando Feedforward + PID
        // double totalOutput = feedforwardOutput + pidOutput;

        // //kV = 1,625

        // elevatorSubsystem.elevatorLeftMotor.setVoltage(totalOutput);

        elevatorSubsystem.m_pidController.setReference(elevatorSubsystem.stateElevator.position, ControlType.kPosition);

        // double feedforward = feedforward.calculate(elevatorSubsystem.elevatorEncoder.getVelocity());
        // elevatorSubsystem.m_pidController.setReference(
        //     elevatorSubsystem.stateElevator.position,
        //     ControlType.kPosition,
        //     ClosedLoopSlot.kSlot0);
    }
  
    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        System.out.println("Parou");
    }
  
    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
      return elevatorSubsystem.modeElevator == ModeElevator.MANUAL || elevatorSubsystem.atDesiredPosition();
    }
}
