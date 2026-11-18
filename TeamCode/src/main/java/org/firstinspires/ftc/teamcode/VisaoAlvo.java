package org.firstinspires.ftc.teamcode;


import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class VisaoAlvo {
    private AprilTagProcessor aprilTag;
    private VisionPortal portal;

    public void init(HardwareMap hw) {
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();

        portal = new VisionPortal.Builder()
                .setCamera(hw.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .setCameraResolution(new Size(640, 480))
                .build();
    }

    /** Melhor alvo visível (cluster mais próximo, não de cabeça para baixo) ou null. */
    private AprilTagDetection melhorAlvo() {
        AprilTagDetection melhor = null;
        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            if (d.ftcPose == null) continue;
            if (Math.abs(d.ftcPose.roll) > 90) continue;
            if (melhor == null || d.ftcPose.range < melhor.ftcPose.range) melhor = d;
        }
        return melhor;
    }

    /** Distância em metros, ou -1 se não vê nenhum alvo. */
    public double getDistancia() {
        AprilTagDetection d = melhorAlvo();
        return (d == null) ? -1 : d.ftcPose.range;
    }

    /** Ângulo horizontal em graus, ou 0 se não vê nenhum alvo. */
    public double getAngulo() {
        AprilTagDetection d = melhorAlvo();
        return (d == null) ? 0 : d.ftcPose.bearing;
    }

    public void close() {
        if (portal != null) portal.close();
    }
}
