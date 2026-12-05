
package org.firstinspires.ftc.teamcode.aliancaVermelha;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class VisaoVermelha {

    private AprilTagProcessor aprilTag;

    private VisionPortal portal;

    // ==========================================
    // CONFIGURACAO DA CAMERA
    // ==========================================

    public void init(HardwareMap hw) {

        aprilTag = new AprilTagProcessor.Builder()

                .setOutputUnits(
                        DistanceUnit.METER,
                        AngleUnit.DEGREES
                )

                .setDrawAxes(true)

                .setDrawTagOutline(true)

                .build();

        portal = new VisionPortal.Builder()

                .setCamera(
                        hw.get(
                                WebcamName.class,
                                "Webcam 1"
                        )
                )

                .addProcessor(aprilTag)

                .setCameraResolution(
                        new Size(640, 480)
                )

                .build();
    }

    // ==========================================
    // VERIFICAR SE A TAG E VERMELHA
    // ==========================================

    private boolean isTagVermelha(int id) {

        return id >= 30 && id <= 37;
    }

    // ==========================================
    // ENCONTRAR O MELHOR ALVO
    // ==========================================

    public AprilTagSingleDetection melhorAlvo() {

        if (aprilTag == null) {

            return null;
        }

        AprilTagSingleDetection melhor = null;

        for (AprilTagDetection detection
                : aprilTag.getDetections()) {

            // Usa tags individuais com IDs conhecidos

            if (!(detection instanceof AprilTagSingleDetection)) {

                continue;
            }
            AprilTagSingleDetection d = (AprilTagSingleDetection) detection;

            // Ignora as tags fora da faixa da alianca vermelha

            if (!isTagVermelha(d.id)) {

                continue;
            }

            // Ignora tags sem informacoes de pose

            if (d.ftcPose == null) {

                continue;
            }

            if (!Double.isFinite(d.ftcPose.range)
                    || !Double.isFinite(d.ftcPose.bearing)
                    || !Double.isFinite(d.ftcPose.roll)
                    || d.ftcPose.range <= 0) {

                continue;
            }

            // Mantem o criterio do codigo original
            // para ignorar alvos invertidos

            if (Math.abs(d.ftcPose.roll) > 90) {

                continue;
            }

            // Prioriza tags mais proximas do
            // centro horizontal da camera

            if (melhor == null
                    || Math.abs(d.ftcPose.bearing)
                    < Math.abs(
                    melhor.ftcPose.bearing
            )) {

                melhor = d;
            }
        }

        return melhor;
    }

    // ==========================================
    // VERIFICAR SE EXISTE UM ALVO
    // ==========================================

    public boolean temAlvo() {

        return melhorAlvo() != null;
    }

    // ==========================================
    // DISTANCIA EM METROS
    // ==========================================

    public double getDistancia() {

        AprilTagSingleDetection alvo = melhorAlvo();

        if (alvo == null) {

            return -1;
        }

        return alvo.ftcPose.range;
    }

    // ==========================================
    // ANGULO HORIZONTAL EM GRAUS
    // ==========================================

    public double getAngulo() {

        AprilTagSingleDetection alvo = melhorAlvo();

        if (alvo == null) {

            return 0;
        }

        return alvo.ftcPose.bearing;
    }

    // ==========================================
    // ID DA APRILTAG
    // ==========================================

    public int getId() {

        AprilTagSingleDetection alvo = melhorAlvo();

        if (alvo == null) {

            return -1;
        }

        return alvo.id;
    }

    // ==========================================
    // ENCERRAR CAMERA
    // ==========================================

    public void close() {

        if (portal != null) {

            portal.close();

            portal = null;
        }
    }
}
