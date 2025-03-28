// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.RelativeEncoder;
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

public class ElevatorSystem extends SubsystemBase {
  public SparkMax elevatorLeftMotor = new SparkMax(Constants.ElevatorConstants.elevatorLeftMotorID, MotorType.kBrushless);
  public SparkMax elevatorRightMotor = new SparkMax(Constants.ElevatorConstants.elevatorRightMotorID, MotorType.kBrushless);

  private RelativeEncoder elevatorEncoder = elevatorRightMotor.getEncoder();

  SparkMaxConfig configSparkMotorLeft = new SparkMaxConfig();
  SparkMaxConfig configSparkMotorRight = new SparkMaxConfig();

  private PIDController pidController;
  //public ElevatorFeedforward feedforward;

  public ElevatorState stateElevator = ElevatorState.CORAL;
  public ModeElevator modeElevator = ModeElevator.MANUAL;

  private double targetVelocity = 0.0; // Velocidade desejada
    private double targetAcceleration = 0.0; // Aceleração desejada
  

  private final SimpleMotorFeedforward feedforward = 
  new SimpleMotorFeedforward(Constants.ElevatorConstants.kS, Constants.ElevatorConstants.kV, Constants.ElevatorConstants.kA);

  public ElevatorSystem() {
    configSparkMotorLeft
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    
    configSparkMotorRight
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    
    configSparkMotorRight.follow(Constants.ElevatorConstants.elevatorLeftMotorID, true);

    configSparkMotorLeft.smartCurrentLimit(30);
    configSparkMotorRight.smartCurrentLimit(30);

    elevatorLeftMotor.configure(configSparkMotorLeft, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    elevatorRightMotor.configure(configSparkMotorRight, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    pidController = new PIDController(Constants.ElevatorConstants.kP, Constants.ElevatorConstants.kI, Constants.ElevatorConstants.kD);
    pidController.setTolerance(Constants.ElevatorConstants.PID_TOLERANCE);


    pidController.reset();
    zeroElevator();
  }



  @Override
  public void periodic() {
        double currentPosition = getElevatorEncoderPosition();
        double currentVelocity = getTargetVelocity();

        // Cálculo do Feedforward para compensar gravidade
        double feedforwardOutput = feedforward.calculate(currentVelocity) + Constants.ElevatorConstants.kG;

        // Cálculo do PID para atingir a posição alvo
        double pidOutput = pidController.calculate(currentPosition, stateElevator.position);

        // Define a voltagem do motor combinando Feedforward + PID
        double totalOutput = feedforwardOutput + pidOutput;

        //kV = 1,625

        if(!modeElevator.mode){
          elevatorLeftMotor.set(totalOutput);
        }  


    // Primeira coisa a se testar, objetivo e descobrir a tensão minima que o elevador começa a se mover
        // elevatorLeftMotor.setVoltage(0.4);

        //segunda coisa descobrir O KV

        // System.out.println("Velocidade: " + getTargetAcceleration());

        // Enviar dados para o SmartDashboard para monitoramento
        SmartDashboard.putNumber("EncoderElevator", getElevatorEncoderPosition());
        SmartDashboard.putNumber("Posição Alvo", stateElevator.position);
        SmartDashboard.putNumber("Feedforward", feedforwardOutput);
        SmartDashboard.putNumber("PID Output", pidOutput);
        SmartDashboard.putNumber("Saída Final", totalOutput);
        SmartDashboard.putNumber("Current Elevator", elevatorLeftMotor.getOutputCurrent());
       
        
        
        Logger.recordOutput("Elevator/Profile/GoalVelocity", targetVelocity);
        Logger.recordOutput("Elevator/Profile/State", stateElevator.position);


   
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
      // Define a velocidade desejada do motor
      public void setTargetVelocity(double velocity) {
        targetVelocity = velocity;
    }
      public double getTargetVelocity() {
        return targetVelocity;
    }

    // Define a aceleração desejada do motor
    public void setTargetAcceleration(double acceleration) {
        targetAcceleration = acceleration;
    }
    public double getTargetAcceleration() {
        return targetAcceleration;
    }

}
