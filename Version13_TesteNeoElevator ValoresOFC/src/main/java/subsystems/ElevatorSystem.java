// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package subsystems;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;


import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ElevatorState;

import frc.robot.Constants.ModeElevator;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.revrobotics.spark.ClosedLoopSlot;

public class ElevatorSystem extends SubsystemBase {
  public SparkMax elevatorLeftMotor = new SparkMax(Constants.ElevatorConstants.elevatorLeftMotorID, MotorType.kBrushless);
  public SparkMax elevatorRightMotor = new SparkMax(Constants.ElevatorConstants.elevatorRightMotorID, MotorType.kBrushless);

  public SparkClosedLoopController m_pidController = elevatorLeftMotor.getClosedLoopController();

  public RelativeEncoder elevatorEncoder = elevatorLeftMotor.getEncoder();

  public SparkMaxConfig configSparkMotorLeft = new SparkMaxConfig();
  SparkMaxConfig configSparkMotorRight = new SparkMaxConfig();

  public ElevatorState stateElevator = ElevatorState.CORAL;
  public ModeElevator modeElevator = ModeElevator.MANUAL;
  // Após criar o m_pidController:
// ✅ certo
public ClosedLoopSlot pidSlot;

  public ElevatorSystem() {
    configSparkMotorLeft
      .inverted(true)
      .idleMode(IdleMode.kBrake)
      .closedLoop.p(Constants.ElevatorConstants.kP, ClosedLoopSlot.kSlot0)
      .i(Constants.ElevatorConstants.kI, ClosedLoopSlot.kSlot0)
      .d(Constants.ElevatorConstants.kD, ClosedLoopSlot.kSlot0)
      .iZone(0.0, ClosedLoopSlot.kSlot0);
      

      configSparkMotorRight
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    
      configSparkMotorRight.follow(Constants.ElevatorConstants.elevatorLeftMotorID, true);

    configSparkMotorLeft.smartCurrentLimit(60);
    configSparkMotorRight.smartCurrentLimit(60);

    elevatorLeftMotor.configure(configSparkMotorLeft, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    elevatorRightMotor.configure(configSparkMotorRight, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    // pidController.setTolerance(Constants.ElevatorConstants.PID_TOLERANCE);
    
   // ✅ Aqui você pega o slot certo

  zeroElevator();
  }

  @Override
  public void periodic() {
    
    SmartDashboard.putNumber("EncoderElevator", getElevatorEncoderPosition());
    SmartDashboard.putNumber("EncoderElevatorRIGHT", elevatorRightMotor.getEncoder().getPosition());
    SmartDashboard.putNumber("Posição Alvo", stateElevator.position);
    SmartDashboard.putNumber("Current Elevator", elevatorLeftMotor.getOutputCurrent());
  }

  public void moveElevatorManual(double speed){
    SmartDashboard.putNumber("Speed", speed);
    if(modeElevator.mode && getElevatorEncoderPosition() <= 5 && speed <= 0){
      elevatorLeftMotor.set(-speed * Constants.ElevatorConstants.ELEVATOR_MANUAL_SPEED);
    } else if(modeElevator.mode && getElevatorEncoderPosition() >= 300 && speed > 5){
      elevatorLeftMotor.set(-speed * Constants.ElevatorConstants.ELEVATOR_MANUAL_SPEED);
    } else if(modeElevator.mode && getElevatorEncoderPosition() > 5 && getElevatorEncoderPosition() < 300){
      elevatorLeftMotor.set(-speed * Constants.ElevatorConstants.ELEVATOR_MANUAL_SPEED);
    } else if(modeElevator.mode){
      stopElevator();
    }
  }

  public boolean atDesiredPosition() {
    return isAtSetPointWithTolerance(stateElevator.position);
  }

  public boolean isAtSetPointWithTolerance(Double position) {
    return (getElevatorEncoderPosition() > stateElevator.position - 0.1) &&
        getElevatorEncoderPosition() < stateElevator.position + 0.1;
  }

  public double getElevatorEncoderPosition() {
    return elevatorEncoder.getPosition();
  }

  public void setElevatorEncoderPosition(double position) {
    elevatorEncoder.setPosition(position);
  }

  public void stopElevator(){
    elevatorLeftMotor.stopMotor();
  }

  public void zeroElevator(){
    elevatorEncoder.setPosition(0);
  }

  public void SetCurrentStateElevator(ElevatorState state){
    this.stateElevator = state;
  }

  public void SetCurrentModeElevator(ModeElevator state){
    this.modeElevator = state;
  }

}
