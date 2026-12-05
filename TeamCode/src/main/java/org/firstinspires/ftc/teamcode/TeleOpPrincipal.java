package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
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

    public final int LAUNCHER_TARGET_VELOCITY = 1600;
    public final int LAUNCHER_MIN_VELOCITY = 1200;

    // Velocidade padrão (ticks/s) usada quando a câmera NÃO detecta o alvo, por bola.
    public final double VELOCIDADE_PADRAO_POLEN = 1500;
    public final double VELOCIDADE_PADRAO_NECTAR = 1620;

    // ---- PIDF do launcher ----
    // O padrão do hub (P=10, I=3, D=0, F=0) não tem feedforward: o motor só "descobre" a
    // potência certa pelo acúmulo do I, o que causa a subida lenta (2-3 s) e a oscilação.
    // F = 32767 / velocidade máxima do motor (ticks/s) dá a potência base já no início.
    // 2600 é a máxima que você observou; MEÇA a real (setPower(1.0) e leia getVelocity())
    // e ajuste aqui.
    public final double LAUNCHER_MAX_VELOCITY = 2600;
    public final double LAUNCHER_P = 10;
    public final double LAUNCHER_I = 0;
    public final double LAUNCHER_D = 0;
    public final double LAUNCHER_F = 32767.0 / LAUNCHER_MAX_VELOCITY;

    // Velocidade (ticks/s) do launcher girando ao contrário para soltar o néctar preso.
    // VALOR INICIAL DE TESTE: ajuste até soltar a bola sem esforçar o motor.
    public final int LAUNCHER_REVERSE_VELOCITY = 400;

    // Só inverte o sentido depois que o launcher já desacelerou abaixo disso (ticks/s),
    // para não "bater" de 1600 para negativo de uma vez.
    final double REVERSE_SAFE_SPEED = 200;

    // Modo reverso começa ligado; o right bumper liga/desliga.
    boolean reversoAtivo = true;
    boolean rbAnterior = false;

    final double SERVO_POLEN_POS = 0.37 ;
    final double SERVO_NECTAR_POS = 0.84;

    // Qual bola está configurada no shooter (Y = pólen, B = néctar).
    // Deve sempre combinar com a posição inicial do servo mandada no init().
    boolean modoPolen = true;


    final double SERVO_FLOWER_OFF = 1.00;
    final double SERVO_FLOWER_ON = 0.57;
    boolean SERVO_FLOWER_POSICAO = false;
    boolean xAnterior = false;

    final double DEADZONE = 0.05;

    final double SPEED_LIMIT = 0.8;


    // MEÇA os seus valores: para cada distância, a velocidade que acerta o alvo
    static final double[] DIST = {0.8, 1.2, 1.6, 2.0};      // metros
    static final double[] VEL = {1100, 1250, 1400, 1550};  // ticks/s (valores de exemplo)

    double velocidadeAlvo = LAUNCHER_TARGET_VELOCITY;       // ajustada no init() conforme a bola

    // {distância mínima, distância máxima, velocidade}  (metros, ticks/s)
    // Faixas do NÉCTAR (as que você já tinha; assumi que eram dele).
    static final double[][] FAIXAS_NECTAR = {
            {1.20, 1.39, 1480},   // o seu exemplo
            {1.40, 1.59, 1500},
            {1.60, 1.70, 1620},
    };

    // Faixas do PÓLEN: valores PLACEHOLDER, calibre com o robô.
    static final double[][] FAIXAS_POLEN = {
            {1.20, 1.39, 1300},
            {1.40, 1.59, 1400},
            {1.60, 1.70, 1500},
    };

    // Escolhe a tabela conforme a bola atual
    double velocidadePara(double d, boolean polen) {
        double[][] faixas = polen ? FAIXAS_POLEN : FAIXAS_NECTAR;
        for (double[] f : faixas) {
            if (d >= f[0] && d < f[1]) return f[2];
        }
        return -1;
    }

    // Velocidade padrão da bola atual (usada quando a câmera não vê o alvo)
    double velocidadePadrao() {
        return modoPolen ? VELOCIDADE_PADRAO_POLEN : VELOCIDADE_PADRAO_NECTAR;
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
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        servoShooter.setPosition(SERVO_POLEN_POS);
        modoPolen = true;   // combina com a posição do servo acima
        velocidadeAlvo = velocidadePadrao();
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
        } else if (gamepad1.left_bumper) {
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }

        // Botão de lançar
        boolean atirando = gamepad1.right_trigger >= 0.5;

        // A velocidade alvo só é atualizada enquanto NÃO está atirando. Assim, a leitura da
        // câmera oscilando entre faixas não faz a velocidade subir e descer durante o tiro.
        double dist = visao.getDistancia();
        if (!atirando) {
            if (dist > 0) {
                double v = velocidadePara(dist, modoPolen);
                if (v > 0) velocidadeAlvo = v;
            } else {
                // Câmera não detectou nada: usa a velocidade padrão da bola atual
                velocidadeAlvo = velocidadePadrao();
            }
        }

        // Right bumper: liga/desliga o modo reverso do launcher (só no instante do aperto)
        /*
        boolean rbAtual = gamepad1.right_bumper;
        if (rbAtual && !rbAnterior) {
            reversoAtivo = !reversoAtivo;
        }
        rbAnterior = rbAtual;

        if (atirando) {
            // Atirando: velocidade da faixa de distância da bola atual
            launcher.setVelocity(velocidadeAlvo);
        } else if (reversoAtivo) {
            // Parado de atirar: gira ao contrário para soltar o néctar.
            // Se ainda está girando rápido para frente, espera desacelerar antes de inverter.
            if (launcher.getVelocity() > REVERSE_SAFE_SPEED) {
                launcher.setVelocity(0);
            } else {
                launcher.setVelocity(-LAUNCHER_REVERSE_VELOCITY);
            }
        } else {
            launcher.setVelocity(0);
        }
         */

        if(gamepad1.right_trigger >= 0.5){
            launcher.setVelocity((1500));
        }
        else{
            launcher.setVelocity(0);
        }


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
            SERVO_FLOWER_POSICAO = !SERVO_FLOWER_POSICAO;
            servoFlower.setPosition(SERVO_FLOWER_POSICAO ? SERVO_FLOWER_ON : SERVO_FLOWER_OFF);
        }

        xAnterior = xAtual;

        // pronto = velocidade real perto do alvo (e não mais um limite fixo de 1200)
        boolean launcherPronto = Math.abs(launcher.getVelocity() - velocidadeAlvo) <= 50;


        telemetry.addData("Drive", drive);
        telemetry.addData("Turn", turn);
        telemetry.addData("Left Power", leftPower);
        telemetry.addData("Right Power", rightPower);
        telemetry.addData("Velocidade Intake", intake.getPower());
        telemetry.addData("Velocidade do launcher", launcher.getVelocity());
        telemetry.addData("Launcher pronto?", launcherPronto);
        telemetry.addData("Modo reverso ativo?", reversoAtivo);
        telemetry.addData("Bola atual", modoPolen ? "PÓLEN" : "NÉCTAR");
        telemetry.addData("Potencia de saida do launcher", launcher.getPower());
        telemetry.addData("Distância (m)", visao.getDistancia());
        telemetry.addData("Ângulo (graus)", visao.getAngulo());
        telemetry.addData("Velocidade alvo", velocidadeAlvo);
        telemetry.addData("PIDF atual", launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));

    }

    @Override
    public void stop() {
        visao.close();
    }
}