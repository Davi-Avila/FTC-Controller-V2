
package org.firstinspires.ftc.teamcode.aliancaVermelha;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

@Autonomous(name = "Auto Alianca Vermelha", group = "Robot")
public class AutoAliancaVermelha extends LinearOpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotor intake;

    private DcMotorEx launcher;

    private Servo servoShooter;
    private Servo servoFlower;

    private IMU imu;

    private final VisaoVermelha visao = new VisaoVermelha();

    private final ElapsedTime tempoAuto = new ElapsedTime();

    // ==========================================
    // CONFIGURACOES DOS MOTORES
    // ==========================================

    private static final double COUNTS_PER_MOTOR_REV = 537.7;
    private static final double DRIVE_GEAR_REDUCTION = 1.0;
    private static final double WHEEL_DIAMETER_METERS = 0.1016;

    private static final double COUNTS_PER_METER =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION)
                    / (WHEEL_DIAMETER_METERS * Math.PI);

    private static final double DRIVE_SPEED = 0.4;
    private static final double TURN_SPEED = 0.2;

    private static final double HEADING_THRESHOLD = 1.0;

    private static final double P_TURN_GAIN = 0.02;
    private static final double P_DRIVE_GAIN = 0.03;

    // ==========================================
    // CONFIGURACOES DA TRAJETORIA
    // Distancias em metros
    // ==========================================

    private static final double DISTANCIA_LEAVE = 0.60;

    private static final double ANGULO_HIVE = 45.0;

    private static final double DISTANCIA_DISPARO = 1.0;

    private static final double AJUSTE_MAXIMO_FRENTE = 0.30;

    private static final double AJUSTE_MAXIMO_RE = 0.20;

    private static final double DISTANCIA_PARK = 0.60;

    private static final double TEMPO_MAXIMO = 29.0;

    // ==========================================
    // CONFIGURACOES DO LANCADOR
    // ==========================================

    private static final double SHOOTER_VELOCIDADE = 2000;

    private static final double SHOOTER_TOLERANCIA = 100;

    private static final double INTAKE_POWER = 1.0;

    private static final double TEMPO_ALIMENTACAO = 4.0;

    private static final double SERVO_FLOWER_OFF = 1.00;
    private static final double SERVO_FLOWER_ON = 0.57;

    // ==========================================
    // AUTONOMO PRINCIPAL
    // ==========================================

    @Override
    public void runOpMode() {

        try {

            inicializarHardware();

            visao.init(hardwareMap);

            while (opModeInInit()) {

                telemetry.addLine("AUTO ALIANCA VERMELHA");

                telemetry.addData("IMU", getHeading());

                telemetry.addData(
                        "HIVE vermelha",
                        visao.temAlvo()
                );

                telemetry.addData(
                        "Distancia",
                        visao.getDistancia()
                );

                telemetry.addData(
                        "Angulo",
                        visao.getAngulo()
                );

                telemetry.update();

                idle();
            }

            waitForStart();

            if (isStopRequested()) return;

            imu.resetYaw();

            tempoAuto.reset();

            // ==================================
            // ETAPA 1 - LEAVE
            // ==================================

            etapa("1 - LEAVE");

            if (!driveStraight(
                    DRIVE_SPEED,
                    DISTANCIA_LEAVE,
                    0,
                    4.0
            )) {
                return;
            }

            // ==================================
            // ETAPA 2 - GIRAR PARA A HIVE
            // ==================================

            etapa("2 - GIRANDO PARA HIVE");

            boolean giroConcluido = turnToHeading(
                    TURN_SPEED,
                    ANGULO_HIVE,
                    3.0
            );

            // ==================================
            // ETAPA 3 - LOCALIZAR A HIVE
            // ==================================

            double deslocamentoReal = 0;
            double anguloAproximacao = getHeading();

            if (giroConcluido && podeExecutar()) {

                etapa("3 - LOCALIZANDO HIVE VERMELHA");

                boolean encontrouHive = localizarHive();

                if (encontrouHive && podeExecutar()) {

                    etapa("4 - ALINHANDO COM HIVE");

                    boolean alinhado = alinharHive();

                    if (alinhado && podeExecutar()) {

                        AprilTagSingleDetection alvo =
                                visao.melhorAlvo();

                        if (alvo != null) {

                            double distancia =
                                    alvo.ftcPose.range;

                            double ajuste = Range.clip(
                                    distancia - DISTANCIA_DISPARO,
                                    -AJUSTE_MAXIMO_RE,
                                    AJUSTE_MAXIMO_FRENTE
                            );

                            anguloAproximacao = getHeading();

                            double encoderAntes =
                                    getEncoderMedio();

                            boolean aproximou = driveStraight(
                                    0.20,
                                    ajuste,
                                    anguloAproximacao,
                                    2.0
                            );

                            double encoderDepois =
                                    getEncoderMedio();

                            deslocamentoReal =
                                    (encoderDepois - encoderAntes)
                                            / COUNTS_PER_METER;

                            if (aproximou && alinharHive()) {

                                alvo = visao.melhorAlvo();

                                if (alvo != null
                                        && tempoAuto.seconds() < 20
                                        && Math.abs(
                                        alvo.ftcPose.range
                                                - DISTANCIA_DISPARO
                                ) <= 0.15) {

                                    // ==========================
                                    // ETAPA 5 - LANCAMENTO
                                    // ==========================

                                    etapa("5 - LANCANDO BOLINHAS");

                                    lancarBolinhas();
                                }
                            }
                        }
                    }
                }
            }

            // ==================================
            // ETAPA 6 - RETORNO
            // ==================================

            etapa("6 - RETORNANDO");

            if (podeExecutar()
                    && Math.abs(deslocamentoReal) > 0.01) {

                boolean girou = turnToHeading(
                        TURN_SPEED,
                        anguloAproximacao,
                        2.0
                );

                if (!girou) return;

                boolean retornou = driveStraight(
                        0.25,
                        -deslocamentoReal,
                        anguloAproximacao,
                        3.0
                );

                if (!retornou) return;
            }

            // ==================================
            // ETAPA 7 - PARK
            // ==================================

            if (podeExecutar()) {

                etapa("7 - PARK");

                boolean girou = turnToHeading(
                        TURN_SPEED,
                        0,
                        3.0
                );

                if (girou) {

                    driveStraight(
                            DRIVE_SPEED,
                            -DISTANCIA_PARK,
                            0,
                            4.0
                    );
                }
            }

            etapa("AUTONOMO FINALIZADO");

        } finally {

            pararMotores();

            visao.close();
        }
    }

    // ==========================================
    // INICIALIZACAO DO HARDWARE
    // ==========================================

    private void inicializarHardware() {

        leftDrive = hardwareMap.get(
                DcMotor.class,
                "motorEsquerdo"
        );

        rightDrive = hardwareMap.get(
                DcMotor.class,
                "motorDireito"
        );

        intake = hardwareMap.get(
                DcMotor.class,
                "motorIntake"
        );

        launcher = hardwareMap.get(
                DcMotorEx.class,
                "motorShooter"
        );

        servoShooter = hardwareMap.get(
                Servo.class,
                "servoShooter"
        );

        servoFlower = hardwareMap.get(
                Servo.class,
                "servoFlower"
        );

        leftDrive.setDirection(
                DcMotor.Direction.FORWARD
        );

        rightDrive.setDirection(
                DcMotor.Direction.REVERSE
        );

        intake.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        launcher.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        leftDrive.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        rightDrive.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        leftDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        rightDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        leftDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        rightDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        launcher.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        launcher.setVelocity(0);

        intake.setPower(0);

        servoFlower.setPosition(SERVO_FLOWER_OFF);

        RevHubOrientationOnRobot orientacao =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot
                                .LogoFacingDirection.BACKWARD,

                        RevHubOrientationOnRobot
                                .UsbFacingDirection.LEFT
                );

        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(
                new IMU.Parameters(orientacao)
        );
    }

    // ==========================================
    // MOVIMENTACAO COM ENCODERS
    // ==========================================

    private boolean driveStraight(
            double velocidade,
            double distancia,
            double heading,
            double timeout
    ) {

        if (!podeExecutar()) return false;

        int moveCounts = (int) Math.round(
                distancia * COUNTS_PER_METER
        );

        int leftTarget =
                leftDrive.getCurrentPosition() + moveCounts;

        int rightTarget =
                rightDrive.getCurrentPosition() + moveCounts;

        leftDrive.setTargetPosition(leftTarget);

        rightDrive.setTargetPosition(rightTarget);

        leftDrive.setMode(
                DcMotor.RunMode.RUN_TO_POSITION
        );

        rightDrive.setMode(
                DcMotor.RunMode.RUN_TO_POSITION
        );

        velocidade = Math.abs(velocidade);

        ElapsedTime timer = new ElapsedTime();

        try {

            while (podeExecutar()
                    && timer.seconds() < timeout
                    && (leftDrive.isBusy()
                    || rightDrive.isBusy())) {

                double correcao = getSteeringCorrection(
                        heading,
                        P_DRIVE_GAIN
                );

                if (distancia < 0) {

                    correcao *= -1;
                }

                correcao = Range.clip(
                        correcao,
                        -velocidade * 0.8,
                        velocidade * 0.8
                );

                double leftPower = Range.clip(
                        velocidade - correcao,
                        0,
                        1
                );

                double rightPower = Range.clip(
                        velocidade + correcao,
                        0,
                        1
                );

                leftDrive.setPower(leftPower);

                rightDrive.setPower(rightPower);

                telemetry.addData(
                        "Distancia alvo",
                        distancia
                );

                telemetry.addData(
                        "Heading",
                        getHeading()
                );

                telemetry.addData(
                        "Encoder esquerdo",
                        leftDrive.getCurrentPosition()
                );

                telemetry.addData(
                        "Encoder direito",
                        rightDrive.getCurrentPosition()
                );

                telemetry.update();

                idle();
            }

            return podeExecutar()
                    && !leftDrive.isBusy()
                    && !rightDrive.isBusy();

        } finally {

            moveRobot(0, 0);

            modoEncoder();
        }
    }

    // ==========================================
    // ROTACAO COM IMU
    // ==========================================

    private boolean turnToHeading(
            double velocidade,
            double heading,
            double timeout
    ) {

        modoEncoder();

        ElapsedTime timer = new ElapsedTime();

        try {

            while (podeExecutar()
                    && timer.seconds() < timeout) {

                double erro = normalizarAngulo(
                        heading - getHeading()
                );

                if (Math.abs(erro)
                        <= HEADING_THRESHOLD) {

                    return true;
                }

                double giro = Range.clip(
                        erro * P_TURN_GAIN,
                        -velocidade,
                        velocidade
                );

                if (Math.abs(giro) < 0.08) {

                    giro = Math.copySign(
                            0.08,
                            giro
                    );
                }

                moveRobot(0, giro);

                telemetry.addData(
                        "Angulo alvo",
                        heading
                );

                telemetry.addData(
                        "Angulo atual",
                        getHeading()
                );

                telemetry.update();

                idle();
            }

            return false;

        } finally {

            moveRobot(0, 0);
        }
    }

    // ==========================================
    // LOCALIZAR HIVE VERMELHA
    // ==========================================

    private boolean localizarHive() {

        ElapsedTime timer = new ElapsedTime();

        double anguloInicial = getHeading();

        modoEncoder();

        try {

            while (podeExecutar()
                    && timer.seconds() < 3.0) {

                if (visao.temAlvo()) {

                    return true;
                }

                double anguloBusca =
                        anguloInicial
                                + 20 * Math.sin(
                                timer.seconds() * 3
                        );

                double giro = getSteeringCorrection(
                        anguloBusca,
                        P_TURN_GAIN
                );

                moveRobot(
                        0,
                        Range.clip(giro, -0.18, 0.18)
                );

                telemetry.addLine(
                        "Procurando AprilTag vermelha"
                );

                telemetry.update();

                idle();
            }

            return false;

        } finally {

            moveRobot(0, 0);
        }
    }

    // ==========================================
    // ALINHAMENTO COM A CAMERA
    // ==========================================

    private boolean alinharHive() {

        ElapsedTime timer = new ElapsedTime();

        int leiturasCorretas = 0;

        modoEncoder();

        try {

            while (podeExecutar()
                    && timer.seconds() < 3.0) {

                AprilTagSingleDetection alvo =
                        visao.melhorAlvo();

                if (alvo == null) {

                    moveRobot(0, 0);

                    leiturasCorretas = 0;

                    sleep(50);

                    continue;
                }

                double angulo = alvo.ftcPose.bearing;

                if (Math.abs(angulo) <= 2.0) {

                    moveRobot(0, 0);

                    leiturasCorretas++;

                    if (leiturasCorretas >= 5) {

                        return true;
                    }

                } else {

                    leiturasCorretas = 0;

                    double giro = Range.clip(
                            angulo * 0.02,
                            -0.20,
                            0.20
                    );

                    if (Math.abs(giro) < 0.07) {

                        giro = Math.copySign(
                                0.07,
                                giro
                        );
                    }

                    moveRobot(0, giro);
                }

                telemetry.addData(
                        "AprilTag",
                        alvo.id
                );

                telemetry.addData(
                        "Distancia HIVE",
                        alvo.ftcPose.range
                );

                telemetry.addData(
                        "Angulo HIVE",
                        angulo
                );

                telemetry.update();

                sleep(50);
            }

            return false;

        } finally {

            moveRobot(0, 0);
        }
    }

    // ==========================================
    // LANCAMENTO DAS BOLINHAS
    // ==========================================

    private void lancarBolinhas() {

        moveRobot(0, 0);

        ElapsedTime timer = new ElapsedTime();

        launcher.setVelocity(
                SHOOTER_VELOCIDADE
        );

        try {

            // Aguarda o lancador atingir velocidade

            while (podeExecutar()
                    && timer.seconds() < 2.0
                    && tempoAuto.seconds() < 20) {

                if (shooterPronto()) {

                    break;
                }

                telemetry.addData(
                        "Acelerando shooter",
                        launcher.getVelocity()
                );

                telemetry.update();

                idle();
            }

            if (!shooterPronto()
                    || !podeExecutar()
                    || tempoAuto.seconds() >= 20) {

                return;
            }

            // Alimenta as bolinhas pre-carregadas

            timer.reset();

            while (podeExecutar()
                    && timer.seconds() < TEMPO_ALIMENTACAO
                    && tempoAuto.seconds() < 21) {

                AprilTagSingleDetection alvo =
                        visao.melhorAlvo();

                // Interrompe se perder o alvo
                // ou se a HIVE mudar de orientacao.

                if (alvo == null
                        || Math.abs(
                        alvo.ftcPose.bearing
                ) > 5
                        || Math.abs(
                        alvo.ftcPose.range
                                - DISTANCIA_DISPARO
                ) > 0.20) {

                    break;
                }

                if (shooterPronto()) {

                    servoFlower.setPosition(SERVO_FLOWER_ON);
                    intake.setPower(INTAKE_POWER);

                } else {

                    intake.setPower(0);
                }

                telemetry.addData(
                        "Shooter",
                        launcher.getVelocity()
                );

                telemetry.addLine(
                        "Alimentando lancador"
                );

                telemetry.update();

                sleep(30);
            }

        } finally {

            intake.setPower(0);
            servoFlower.setPosition(SERVO_FLOWER_OFF);
            launcher.setVelocity(0);
        }
    }

    private boolean shooterPronto() {

        return Math.abs(
                Math.abs(launcher.getVelocity())
                        - SHOOTER_VELOCIDADE
        ) <= SHOOTER_TOLERANCIA;
    }

    // ==========================================
    // METODOS AUXILIARES
    // ==========================================

    private void moveRobot(
            double drive,
            double turn
    ) {

        double leftPower = drive - turn;

        double rightPower = drive + turn;

        double max = Math.max(
                Math.abs(leftPower),
                Math.abs(rightPower)
        );

        if (max > 1.0) {

            leftPower /= max;

            rightPower /= max;
        }

        leftDrive.setPower(leftPower);

        rightDrive.setPower(rightPower);
    }

    private double getHeading() {

        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    private double getSteeringCorrection(
            double heading,
            double gain
    ) {

        double erro = normalizarAngulo(
                heading - getHeading()
        );

        return Range.clip(
                erro * gain,
                -1,
                1
        );
    }

    private double normalizarAngulo(double angulo) {

        while (angulo > 180) {

            angulo -= 360;
        }

        while (angulo <= -180) {

            angulo += 360;
        }

        return angulo;
    }

    private double getEncoderMedio() {

        return (
                leftDrive.getCurrentPosition()
                        + rightDrive.getCurrentPosition()
        ) / 2.0;
    }

    private void modoEncoder() {

        leftDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        rightDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }

    private boolean podeExecutar() {

        return opModeIsActive()
                && !isStopRequested()
                && tempoAuto.seconds() < TEMPO_MAXIMO;
    }

    private void etapa(String nome) {

        telemetry.addData("Etapa", nome);

        telemetry.addData(
                "Tempo",
                tempoAuto.seconds()
        );

        telemetry.update();
    }

    private void pararMotores() {

        if (leftDrive != null) {

            leftDrive.setPower(0);
        }

        if (rightDrive != null) {

            rightDrive.setPower(0);
        }

        if (intake != null) {

            intake.setPower(0);
        }

        if (launcher != null) {

            launcher.setVelocity(0);

            launcher.setPower(0);
        }

        if (servoFlower != null) {

            servoFlower.setPosition(
                    SERVO_FLOWER_OFF
            );
        }
    }
}
