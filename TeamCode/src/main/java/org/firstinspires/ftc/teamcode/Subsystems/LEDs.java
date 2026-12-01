package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.dashboard.config.Config;

@Config
public class LEDs {

    private final Servo led1;
    private final Servo led2;

    private final Vision vision;

    public static double ALIGNMENT_TOLERANCE = 2.5;

    public static double GREEN = 0.500;
    public static double ORANGE = 0.333;

    private boolean aligned = false;

    public LEDs(HardwareMap hardwareMap, Vision vision) {
        this.vision = vision;

        led1 = hardwareMap.get(Servo.class, "led1");
        led2 = hardwareMap.get(Servo.class, "led2");

        setColor(ORANGE);
    }

    public void update() {

        aligned = vision.hasTarget()
                && Math.abs(vision.getTx()) <= ALIGNMENT_TOLERANCE;

        if (aligned) {
            setColor(GREEN);
        } else {
            setColor(ORANGE);
        }
    }

    public void setColor(double color) {
        led1.setPosition(color);
        led2.setPosition(color);
    }

    public boolean isAligned() {
        return aligned;
    }
}