package frc.robot.subsystems;

import java.util.HashMap;
import java.util.Map;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.IntakeState;

public class Intake1 extends SubsystemBase {
    private TalonFX motor = new TalonFX(21, "rio");

    public enum IntakeState1 {
        DEFAULT
    };

    private Map<IntakeState, Double> stateMap = new HashMap<>();
    private IntakeState state = IntakeState.DEFAULT;

    public Intake1(){
        motor.setNeutralMode(NeutralModeValue.Brake);
        stateMap.put(IntakeState.DEFAULT, -0.3);

        this.setDefaultCommand(this.set(IntakeState.DEFAULT).repeatedly());
    }

    public Command set(IntakeState state) {
        this.state = state;
        return this.runOnce(() -> {
            motor.setVoltage(stateMap.get(state));
        });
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
