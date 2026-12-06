package org.firstinspires.ftc.teamcode.common.subsystems;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


public class FlowerIntake {
    private final Servo servo;
    private final double SERVO_FLOWER_INTAKE_OUT = 0.6;
    private boolean prevDPadUp;


    public FlowerIntake( HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "flowerServo");
        servo.setPosition(0);
    }
    public void run( Gamepad gamepad2,
                     Telemetry telemetry) {
        if(gamepad2.dpad_up && !prevDPadUp) {
            if (servo.getPosition() == 0) {
                servo.setPosition(SERVO_FLOWER_INTAKE_OUT);
            } else {
                servo.setPosition(0);}

        prevDPadUp = gamepad2.dpad_up;}

        telemetry.addData("flowerServo Pose", servo.getPosition());
    }
    public void setPose(double pose){
        servo.setPosition(pose);
    }
}