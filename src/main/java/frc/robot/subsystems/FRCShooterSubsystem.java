// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.MecanumDriveConstants;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class FRCShooterSubsystem extends SubsystemBase {

  TalonFX m_ShooterTalonFXAlpha = new TalonFX(1);
  TalonFX m_ShooterTalonFXBeta = new TalonFX(2);

  DutyCycleOut firingCycleOut = new DutyCycleOut(0);

  SparkMax m_AimSparkMax = new SparkMax(100, MotorType.kBrushless);

  SparkClosedLoopController m_AimingClosedLoop;
  RelativeEncoder m_AimingEncoder;


  public FRCShooterSubsystem() {

    m_AimingClosedLoop = m_AimSparkMax.getClosedLoopController();
    m_AimingEncoder = m_AimSparkMax.getEncoder();

    var ShooterConfig = new TalonFXConfiguration();
    ShooterConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    m_ShooterTalonFXAlpha.getConfigurator().apply(ShooterConfig);
    m_ShooterTalonFXBeta.getConfigurator().apply(ShooterConfig);

    SparkMaxConfig config = new SparkMaxConfig();
      config
          .smartCurrentLimit(MecanumDriveConstants.kSmartCurrentLimit)
          .idleMode(IdleMode.kBrake);

      config.encoder
          .positionConversionFactor(ElevatorConstants.kPosConvFactor)
          .velocityConversionFactor(ElevatorConstants.kVelConvFactor);

      config.closedLoop
          .pid(ElevatorConstants.kPIDp, ElevatorConstants.kPIDi, ElevatorConstants.kPIDd);

      config.closedLoop.maxMotion
          .cruiseVelocity(ElevatorConstants.kMaxVelocity)
          .maxAcceleration(ElevatorConstants.kMaxAcceleration);

      config.inverted(ElevatorConstants.kElevatorMotorInverted);

      m_AimSparkMax.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  private void ShooterAimingControl(double velocity) {
    m_AimingClosedLoop.setSetpoint(velocity, ControlType.kMAXMotionVelocityControl);
  }

   private void ShooterVelocityControlRPM(double voltage) {
    firingCycleOut.Output = voltage;
    m_ShooterTalonFXAlpha.setControl(firingCycleOut);
    m_ShooterTalonFXBeta.setControl(firingCycleOut);
  }

  public Command OperateShooter(BooleanSupplier ActiveSupplier) {
    return startEnd(
        () -> ShooterVelocityControlRPM(1),
        () -> ShooterVelocityControlRPM(0)
        );
  }
//   @Override
//   public void periodic() {
//   }

}


