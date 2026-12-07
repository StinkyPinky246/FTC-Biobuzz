package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.DriveTrain;

public class LiveView {
    private static final double PERIOD_S = 0.05;
    private static final double MM_PER_IN = 25.4;
    private static final double HALF_IN = 9.0;
    private static final int TRAIL = 300;

    private final FtcDashboard dashboard = FtcDashboard.getInstance();
    private final ElapsedTime clock = new ElapsedTime();
    private final double[] trailX = new double[TRAIL];
    private final double[] trailY = new double[TRAIL];
    private int trailCount = 0;
    private int trailNext = 0;
    private double last = -1;
    private TelemetryPacket packet = new TelemetryPacket();

    public void clearTrail() {
        trailCount = 0;
        trailNext = 0;
    }

    public void put(String key, Object value) {
        packet.put(key, value);
    }

    public void send(String state, DriveTrain drive, PodOdometry odo) {
        double t = clock.seconds();
        if (dashboard == null || (last >= 0 && t - last < PERIOD_S)) {
            return;
        }
        last = t;
        packet.put("state", state);
        double[] c = drive.lastCommand();
        double[] p = drive.lastPowers();
        packet.put("cmd forward", c[0]);
        packet.put("cmd strafe", c[1]);
        packet.put("cmd turn", c[2]);
        packet.put("power FL", p[0]);
        packet.put("power FR", p[1]);
        packet.put("power BL", p[2]);
        packet.put("power BR", p[3]);
        packet.put("voltage", drive.voltage());
        if (odo != null) {
            packet.put("x mm", odo.x());
            packet.put("y mm", odo.y());
            packet.put("heading deg", Math.toDegrees(odo.heading()));
            packet.put("speed forward mm/s", odo.velForward());
            packet.put("speed left mm/s", odo.velLeft());
            packet.put("turn deg/s", Math.toDegrees(odo.omega()));
            draw(packet.fieldOverlay(), odo);
        }
        dashboard.sendTelemetryPacket(packet);
        packet = new TelemetryPacket();
    }

    private void draw(Canvas canvas, PodOdometry odo) {
        double x = odo.x() / MM_PER_IN;
        double y = odo.y() / MM_PER_IN;
        double h = odo.heading();
        trailX[trailNext] = x;
        trailY[trailNext] = y;
        trailNext = (trailNext + 1) % TRAIL;
        trailCount = Math.min(TRAIL, trailCount + 1);

        double[] xs = new double[trailCount];
        double[] ys = new double[trailCount];
        int start = (trailNext - trailCount + TRAIL) % TRAIL;
        for (int i = 0; i < trailCount; i++) {
            xs[i] = trailX[(start + i) % TRAIL];
            ys[i] = trailY[(start + i) % TRAIL];
        }
        canvas.setStroke("#3F51B5");
        canvas.setStrokeWidth(1);
        canvas.strokePolyline(xs, ys);

        double c = Math.cos(h);
        double s = Math.sin(h);
        double[] cx = {HALF_IN, HALF_IN, -HALF_IN, -HALF_IN};
        double[] cy = {HALF_IN, -HALF_IN, -HALF_IN, HALF_IN};
        double[] bx = new double[4];
        double[] by = new double[4];
        for (int i = 0; i < 4; i++) {
            bx[i] = x + cx[i] * c - cy[i] * s;
            by[i] = y + cx[i] * s + cy[i] * c;
        }
        canvas.setStroke("#E65100");
        canvas.setStrokeWidth(2);
        canvas.strokePolygon(bx, by);
        canvas.strokeLine(x, y, x + HALF_IN * c, y + HALF_IN * s);
    }
}
