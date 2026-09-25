package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Transfer Subsystem
 * A single motor spinning a gecko wheel — moves game pieces from intake
 * toward the launcher/scoring mechanism. On/off only, no direction or
 * speed logic yet — add that once the mechanism is proven out on-robot
 * and you know what behavior it actually needs (same approach as Intake).
 *
 * ASSUMED hardware config name "transfer" — change TRANSFER_NAME below if
 * your robot config uses something else.
 */
public class Transfer {

    private static final String TRANSFER_NAME = "transfer";
    public static double TRANSFER_POWER = 1.0;

    private final DcMotor transfer;
    private boolean on = false;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD); // flip if it spins backward
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void on() {
        on = true;
        transfer.setPower(TRANSFER_POWER);
    }

    public void off() {
        on = false;
        transfer.setPower(0.0);
    }

    public void toggle() {
        if (on) off(); else on();
    }

    public boolean isOn() {
        return on;
    }
}