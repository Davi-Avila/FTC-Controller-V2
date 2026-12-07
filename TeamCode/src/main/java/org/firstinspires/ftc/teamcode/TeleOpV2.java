package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class TeleOpV2 extends OpMode {

    private final VisaoAlvo visao = new VisaoAlvo();
    private DcMotor leftDrive, rightDrive, intake;
    private DcMotorEx launcher;
    private Servo servoShooter, servoFlower;

    //152 ou 151 distancia
    final double VEL_POLEN = 1375;
    final double VEL_NECTAR = 1600;
    final double DIST_POLEN = 1.52;
    final double DIST_NECTAR = 1.40;
    final double TOLERANCIA = 0.10;
    final double FEED_TOLERANCIA = 40;
    final double FEED_POWER = 0.7;

    final double LAUNCHER_MAX_VELOCITY = 2600;
    final double LAUNCHER_P = 10;
    final double LAUNCHER_I = 0;
    final double LAUNCHER_D = 0;
    final double LAUNCHER_F = 32767.0 / LAUNCHER_MAX_VELOCITY;

    final int LAUNCHER_REVERSE_VELOCITY = 600;
    final int LAUNCHER_REVERSE_A = 2000;
    final double REVERSE_SAFE_SPEED = 200;
    boolean reversoAtivo = true;
    boolean rbAnterior = false;

    final double SERVO_POLEN_POS = 0.39;
    final double SERVO_NECTAR_POS = 0.84;
    boolean modoPolen = true;

    final double SERVO_FLOWER_OFF = 1.00;
    final double SERVO_FLOWER_ON = 0.57;
    boolean flowerOn = false;
    boolean xAnterior = false;

    boolean naDistanciaAnt = false;

    final double DEADZONE = 0.05;
    final double SPEED_LIMIT = 0.8;

    @Override
    public void init() {
        leftDrive = hardwareMap.get(DcMotor.class, "motorEsquerdo");
        rightDrive = hardwareMap.get(DcMotor.class, "motorDireito");
        intake = hardwareMap.get(DcMotor.class, "motorIntake");
        launcher = hardwareMap.get(DcMotorEx.class, "motorShooter");
        servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        servoFlower = hardwareMap.get(Servo.class, "servoFlower");

        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        servoShooter.setPosition(SERVO_POLEN_POS);
        servoFlower.setPosition(SERVO_FLOWER_OFF);
        visao.init(hardwareMap);
    }

    @Override
    public void loop() {
        double drive = -gamepad1.left_stick_y;
        double turn = gamepad1.left_stick_x;

        if (Math.abs(drive) < DEADZONE) drive = 0;
        if (Math.abs(turn) < DEADZONE) turn = 0;

        if (gamepad1.dpad_up) drive = 1;
        if (gamepad1.dpad_down) drive = -1;
        if (gamepad1.dpad_left) turn = -1;
        if (gamepad1.dpad_right) turn = 1;

        drive = Math.copySign(drive * drive, drive);
        turn = Math.copySign(turn * turn, turn);

        double leftPower = drive + turn;
        double rightPower = drive - turn;
        double max = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));

        leftDrive.setPower(leftPower / max * SPEED_LIMIT);
        rightDrive.setPower(rightPower / max * SPEED_LIMIT);

        if (gamepad1.y) {
            servoShooter.setPosition(SERVO_POLEN_POS);
            modoPolen = true;
        }
        if (gamepad1.b) {
            servoShooter.setPosition(SERVO_NECTAR_POS);
            modoPolen = false;
        }

        boolean xAtual = gamepad1.x;
        if (xAtual && !xAnterior) {
            flowerOn = !flowerOn;
            servoFlower.setPosition(flowerOn ? SERVO_FLOWER_ON : SERVO_FLOWER_OFF);
        }
        xAnterior = xAtual;

        double velocidadeAlvo = modoPolen ? VEL_POLEN : VEL_NECTAR;

        boolean rbAtual = gamepad1.right_bumper;
        if (rbAtual && !rbAnterior) reversoAtivo = !reversoAtivo;
        rbAnterior = rbAtual;

        if (gamepad1.a) {
            launcher.setVelocity(-LAUNCHER_REVERSE_A);
        } else if (gamepad1.right_trigger >= 0.5) {
            launcher.setVelocity(velocidadeAlvo);
        } else if (reversoAtivo) {
            launcher.setVelocity(launcher.getVelocity() > REVERSE_SAFE_SPEED ? 0 : -LAUNCHER_REVERSE_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }


        boolean alimentando = gamepad1.right_trigger >= 0.5 && launcher.getVelocity() >= velocidadeAlvo - FEED_TOLERANCIA;
        if (gamepad1.left_trigger >= 0.5) {
            intake.setPower(1);
        } else if (alimentando) {
            intake.setPower(FEED_POWER);
        } else if (gamepad1.left_bumper) {
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }

        double dist = visao.getDistancia();
        double distAlvo = modoPolen ? DIST_POLEN : DIST_NECTAR;
        boolean naDistancia = dist > 0 && Math.abs(dist - distAlvo) <= TOLERANCIA;
        if (naDistancia && !naDistanciaAnt) {
            gamepad1.rumble(400);
            telemetry.speak("distancia ok");
        }
        naDistanciaAnt = naDistancia;

        boolean launcherPronto = Math.abs(launcher.getVelocity() - velocidadeAlvo) <= 50;

        telemetry.addData("Bola", modoPolen ? "PÓLEN" : "NÉCTAR");
        telemetry.addData("NA DISTÂNCIA", naDistancia);
        telemetry.addData("Distância (m)", dist);
        telemetry.addData("Falta (m)", dist > 0 ? dist - distAlvo : 0);
        telemetry.addData("Ângulo (graus)", visao.getAngulo());
        telemetry.addData("Velocidade alvo", velocidadeAlvo);
        telemetry.addData("Velocidade launcher", launcher.getVelocity());
        telemetry.addData("Launcher pronto?", launcherPronto);
        telemetry.addData("Alimentando", alimentando);
        telemetry.addData("Reverso ativo?", reversoAtivo);
    }

    @Override
    public void stop() {
        visao.close();
    }
}