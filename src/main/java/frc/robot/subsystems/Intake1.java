package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake1 extends SubsystemBase {
    private TalonFX motor = new TalonFX(21, "rio");

    public Intake1(){
        motor.setNeutralMode(NeutralModeValue.Brake);
    }

    public Command runIntakeForSeconds(double voltage, double durationSeconds) {
        return this.runOnce(() -> motor.setVoltage(voltage))
            .andThen(Commands.waitSeconds(durationSeconds))
            .andThen(this.runOnce(() -> motor.setVoltage(0)));
    }

    public Command eStop() {
        return this.runOnce(() -> {
            motor.setVoltage(0);
        });
    }

}
