package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConstants;

public class PodOdometry {
    private static final double VEL_TAU_S = 0.1;

    private final GoBildaPinpointDriver pinpoint;
    private final DriveCalibration cal;
    private final ElapsedTime clock = new ElapsedTime();

    private int lastX;
    private int lastY;
    private double lastRawHeading;
    private double lastTime;
    private double biasRadPerS = 0;
    private double biasAccum = 0;
    private double headingZero = 0;
    private double heading = 0;

    private double x = 0;
    private double y = 0;
    private double totalForward = 0;
    private double totalLeft = 0;
    private double velForward = 0;
    private double velLeft = 0;
    private double omega = 0;

    public PodOdometry(HardwareMap hardwareMap, DriveCalibration cal) {
        this.cal = cal;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        pinpoint.update();
        sync();
    }

    public static PodOdometry tryCreate(HardwareMap hardwareMap, DriveCalibration cal) {
        try {
            return new PodOdometry(hardwareMap, cal);
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    public void recalibrateGyro() {
        pinpoint.recalibrateIMU();
    }

    public void sync() {
        lastX = pinpoint.getEncoderX();
        lastY = pinpoint.getEncoderY();
        lastRawHeading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        lastTime = clock.seconds();
    }

    public void setBias(double radPerS) {
        biasRadPerS = radPerS;
    }

    public double bias() {
        return biasRadPerS;
    }

    public void update() {
        pinpoint.update();
        int ex = pinpoint.getEncoderX();
        int ey = pinpoint.getEncoderY();
        double rawHeading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        double now = clock.seconds();
        double dt = Math.max(1e-4, now - lastTime);

        double dxRaw = (ex - lastX) / RobotConstants.POD_TICKS_PER_MM;
        double dyRaw = (ey - lastY) / RobotConstants.POD_TICKS_PER_MM;
        double fwd = cal.forwardSign * (cal.forwardOnY ? dyRaw : dxRaw);
        double left = cal.leftSign * (cal.forwardOnY ? dxRaw : dyRaw);

        double a = Math.toRadians(cal.podAngleDeg);
        double c = Math.cos(a);
        double s = Math.sin(a);
        double fwdC = c * fwd + s * left;
        double leftC = -s * fwd + c * left;

        biasAccum += biasRadPerS * dt;
        double newHeading = rawHeading - biasAccum - headingZero;
        double dTheta = (rawHeading - lastRawHeading) - biasRadPerS * dt;

        double dF = fwdC + dTheta * cal.forwardPodLeftMm;
        double dL = leftC - dTheta * cal.sidePodForwardMm;

        double mid = heading + dTheta / 2;
        x += dF * Math.cos(mid) - dL * Math.sin(mid);
        y += dF * Math.sin(mid) + dL * Math.cos(mid);
        totalForward += dF;
        totalLeft += dL;

        double k = Math.min(1.0, dt / VEL_TAU_S);
        velForward += k * (dF / dt - velForward);
        velLeft += k * (dL / dt - velLeft);
        omega += k * (dTheta / dt - omega);

        heading = newHeading;
        lastX = ex;
        lastY = ey;
        lastRawHeading = rawHeading;
        lastTime = now;
    }

    public void resetPose() {
        x = 0;
        y = 0;
        headingZero += heading;
        heading = 0;
    }

    public double x() {
        return x;
    }

    public double y() {
        return y;
    }

    public double heading() {
        return heading;
    }

    public double totalForward() {
        return totalForward;
    }

    public double totalLeft() {
        return totalLeft;
    }

    public double velForward() {
        return velForward;
    }

    public double velLeft() {
        return velLeft;
    }

    public double omega() {
        return omega;
    }

    public int rawX() {
        return pinpoint.getEncoderX();
    }

    public int rawY() {
        return pinpoint.getEncoderY();
    }

    public String status() {
        return String.valueOf(pinpoint.getDeviceStatus());
    }
}
