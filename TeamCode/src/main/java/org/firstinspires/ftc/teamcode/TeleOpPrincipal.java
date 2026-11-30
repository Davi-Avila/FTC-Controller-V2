package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class TeleOpPrincipal extends OpMode {

    private final VisaoAlvo visao = new VisaoAlvo();
    private DcMotor leftDrive = null;
    private DcMotor rightDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private Servo servoShooter = null;
    private Servo servoFlower = null;

    double leftPower;
    double rightPower;

    public final int LAUNCHER_TARGET_VELOCITY = 1400;
    public final int LAUNCHER_MIN_VELOCITY = 1200;

    final double SERVO_POLEN_POS = 0.30;
    final double SERVO_NECTAR_POS = 0.65;

    final double SERVO_FLOWER_OFF = 1.00;
    final double SERVO_FLOWER_ON = 0.57;
    boolean SERVO_FLOWER_POSICAO = false;
    boolean xAnterior = false;

    final double DEADZONE = 0.05;

    final double SPEED_LIMIT = 0.8;



    // MEÇA os seus valores: para cada distância, a velocidade que acerta o alvo
    static final double[] DIST = {0.8, 1.2, 1.6, 2.0};      // metros
    static final double[] VEL  = {1100, 1250, 1400, 1550};  // ticks/s (valores de exemplo)

    double velocidadeAlvo = LAUNCHER_TARGET_VELOCITY;       // usada se nunca viu o alvo

    double velocidadePara(double d) {
        if (d <= DIST[0]) return VEL[0];
        for (int i = 1; i < DIST.length; i++) {
            if (d <= DIST[i]) {
                double t = (d - DIST[i - 1]) / (DIST[i] - DIST[i - 1]);
                return VEL[i - 1] + t * (VEL[i] - VEL[i - 1]);
            }
        }
        return VEL[VEL.length - 1];
    }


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

        servoShooter.setPosition(SERVO_POLEN_POS);
        servoFlower.setPosition(SERVO_FLOWER_OFF);
        SERVO_FLOWER_POSICAO = false;
        visao.init(hardwareMap);

    }

    @Override
    public void loop() {

        double drive = -gamepad1.left_stick_y;
        double turn = gamepad1.left_stick_x;

        // Zona morta: evita que o robô se mova sozinho por ruído do analógico
        if (Math.abs(drive) < DEADZONE) drive = 0;
        if (Math.abs(turn) < DEADZONE) turn = 0;

        if (gamepad1.dpad_up) drive = 1;
        if (gamepad1.dpad_down) drive = -1;
        if (gamepad1.dpad_left) turn = -1;
        if (gamepad1.dpad_right) turn = 1;

        // Curva de resposta quadrática (mantendo o sinal): deixa o controle mais fino em
        // baixas velocidades sem perder a potência máxima quando o stick está no fim de curso.
        drive = Math.copySign(drive * drive, drive);
        turn = Math.copySign(turn * turn, turn);

        // Mixagem clássica de arcade drive.
        leftPower = drive + turn;
        rightPower = drive - turn;

        // Normalização: só reduz potência se algum motor passar de 1.0, preservando a
        // proporção entre os dois lados (mantém a curva/raio de giro pretendido)
        double max = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));
        leftPower /= max;
        rightPower /= max;

        // Limite de velocidade máxima
        leftPower *= SPEED_LIMIT;
        rightPower *= SPEED_LIMIT;

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);


        //intake
        if (gamepad1.left_trigger >= 0.5) {
            intake.setPower(1);
        } else {
            intake.setPower(0);
        }

        double dist = visao.getDistancia();
        if (dist > 0) {
            velocidadeAlvo = velocidadePara(dist);   // se perder o alvo, mantém o último valor
        }

        if (gamepad1.right_trigger >= 0.5) {
            launcher.setVelocity(velocidadeAlvo);
        } else {
            launcher.setVelocity(0);
        }

        if(gamepad1.y){
            servoShooter.setPosition(SERVO_POLEN_POS);
        }
        if(gamepad1.b){
            servoShooter.setPosition(SERVO_NECTAR_POS);
        }

        boolean xAtual = gamepad1.x;

        if (xAtual && !xAnterior) {   // só no instante em que o botão é apertado
            SERVO_FLOWER_POSICAO = !SERVO_FLOWER_POSICAO;
            servoFlower.setPosition(SERVO_FLOWER_POSICAO ? SERVO_FLOWER_ON : SERVO_FLOWER_OFF);
        }

        xAnterior = xAtual;           // atualiza no fim, a cada ciclo

        // pronto = velocidade real perto do alvo (e não mais um limite fixo de 1200)
        boolean launcherPronto = Math.abs(launcher.getVelocity() - velocidadeAlvo) <= 50;


        telemetry.addData("Drive", drive);
        telemetry.addData("Turn", turn);
        telemetry.addData("Left Power", leftPower);
        telemetry.addData("Right Power", rightPower);
        telemetry.addData("Velocidade Intake", intake.getPower());
        telemetry.addData("Velocidade do launcher", launcher.getVelocity());
        telemetry.addData("Launcher pronto?", launcherPronto);
        telemetry.addData("Potencia de saida do launcher", launcher.getPower());
        telemetry.addData("Distância (m)", visao.getDistancia());
        telemetry.addData("Ângulo (graus)", visao.getAngulo());
        telemetry.addData("Velocidade alvo", velocidadeAlvo);

    }

    @Override
    public void stop() {
        visao.close();
    }
}