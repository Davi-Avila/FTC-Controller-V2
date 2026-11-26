/*
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

*/


/**
 * TestDist: teste de distância e calibração do lançador.
 *
 * PARA QUE SERVE
 * Você coloca o robô a uma distância do CELL, acha a velocidade do lançador que acerta
 * e grava o ponto (distância, velocidade). Com 5 ou 6 pontos, copia as linhas DIST/VEL
 * da telemetria para dentro do TeleOpPrincipal.
 *
 * O QUE É CADA PEÇA DO ROBÔ (nomes que aparecem na configuração do Driver Hub)
 *
 *   motorEsquerdo / motorDireito  = motores das rodas (andar). NÃO usados neste teste.
 *
 *   motorIntake    = INTAKE. É o rolo de rodinhas na frente do robô que PUXA as bolas
 *                    (POLLEN/NECTAR) para dentro. NÃO usado neste teste.
 *
 *   servoEsquerdo / servoDireito = servos das rodas laterais do intake, que ajudam a
 *                    puxar a bola para dentro. NÃO usados neste teste.
 *
 *   motorShooter   = SHOOTER (lançador), no código chamado "launcher". É o motor que gira
 *                    o FLYWHEEL: a roda rápida que cospe a bola para o CELL.
 *                    A força do tiro é a velocidade desse motor.
 *
 *   servoShooter   = "windmill". É o servo que EMPURRA a bola até o flywheel.
 *                    Ele só leva a bola; quem lança é o motorShooter.
 *
 * ONDE MEXER NA VELOCIDADE
 *   1) Durante o teste: no controle, DPAD cima/baixo (+25/-25) e direita/esquerda (+100/-100).
 *   2) Velocidade com que o teste COMEÇA: constante VELOCIDADE_INICIAL logo abaixo.
 *   Unidade: ticks por segundo (quanto maior, mais forte o tiro).
 *
 * CONTROLES (gamepad1)
 *   DPAD cima/baixo   velocidade +25 / -25 ticks/s
 *   DPAD direita/esq  velocidade +100 / -100 ticks/s
 *   Gatilho direito   gira o lançador (flywheel) na velocidade escolhida
 *   Gatilho esquerdo  alimenta a bola (servoShooter), só com o lançador pronto
 *   A                 grava o ponto (distância média, velocidade escolhida)
 *   Y                 apaga o último ponto
 */

/*
@Disabled
@TeleOp(name = "TestDist", group = "Teste")
public class TestDist extends OpMode {

    // ================== VALORES QUE VOCÊ PODE AJUSTAR ==================

    // Velocidade do lançador (ticks/s) quando o teste começa. Muda depois com o DPAD.
    private static final int VELOCIDADE_INICIAL = 1250;

    // "Pronto" = velocidade real dentro de ±50 ticks/s da escolhida. Só então a bola é alimentada.
    private static final int TOLERANCIA_PRONTO = 50;

    // A distância oscila um pouco; usamos a média das últimas 10 leituras.
    private static final int AMOSTRAS_MEDIA = 10;

    // Se ficar 20 ciclos sem ver a tag, a média é apagada (evita gravar distância antiga).
    private static final int CICLOS_SEM_ALVO_PARA_LIMPAR = 20;

    // ===================================================================

    /** Um ponto de calibração: a que distância foi e qual velocidade acertou. */
    /*
    private static class Ponto {
        final double dist;
        final int vel;

        Ponto(double dist, int vel) {
            this.dist = dist;
            this.vel = vel;
        }
    }

    // Câmera: lê as AprilTags e devolve distância e ângulo (classe VisaoAlvo).
    private final VisaoAlvo visao = new VisaoAlvo();

    // SHOOTER: motor que gira o flywheel (a roda que lança a bola).
    private DcMotorEx launcher;

    // Servo que empurra a bola até o flywheel (windmill).
    private CRServo windmillServo;

    // Velocidade escolhida para o lançador, em ticks/s.
    private int velocidade = VELOCIDADE_INICIAL;

    // Últimas leituras de distância, para calcular a média.
    private final double[] amostras = new double[AMOSTRAS_MEDIA];
    private int qtdAmostras = 0;
    private int proxAmostra = 0;
    private int ciclosSemAlvo = 0;

    // Pontos gravados com o botão A.
    private final List<Ponto> pontos = new ArrayList<>();
    private String aviso = "";

    // Estado anterior dos botões, para contar um clique só (e não repetir enquanto segura).
    private boolean antCima, antBaixo, antDir, antEsq, antA, antY;

    @Override
    public void init() {
        // Busca os dispositivos pelo nome exato da configuração do Driver Hub.
        launcher = hardwareMap.get(DcMotorEx.class, "motorShooter");
        windmillServo = hardwareMap.get(CRServo.class, "servoShooter");

        // Mesmas direções do TeleOpPrincipal (launcher) e do CodigoQR (windmill).
        // Se o flywheel girar para o lado errado ou o servo empurrar ao contrário, é aqui.
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // permite controlar por velocidade
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setPower(0);

        // Liga a câmera (webcam "Webcam 1").
        visao.init(hardwareMap);
    }

    @Override
    public void loop() {
        // ---------- 1) Ajuste da velocidade pelo DPAD (um passo por clique) ----------
        if (gamepad1.dpad_up && !antCima) velocidade += 25;
        if (gamepad1.dpad_down && !antBaixo) velocidade -= 25;
        if (gamepad1.dpad_right && !antDir) velocidade += 100;
        if (gamepad1.dpad_left && !antEsq) velocidade -= 100;
        velocidade = Math.max(0, velocidade); // nunca negativa

        // ---------- 2) Distância até o CELL, lida pela câmera ----------
        double bruta = visao.getDistancia(); // metros; -1 se não vê nenhuma tag
        if (bruta > 0) {
            amostras[proxAmostra] = bruta;
            proxAmostra = (proxAmostra + 1) % AMOSTRAS_MEDIA;
            if (qtdAmostras < AMOSTRAS_MEDIA) qtdAmostras++;
            ciclosSemAlvo = 0;
        } else {
            ciclosSemAlvo++;
            if (ciclosSemAlvo > CICLOS_SEM_ALVO_PARA_LIMPAR) {
                qtdAmostras = 0;
                proxAmostra = 0;
            }
        }
        double media = mediaAmostras();

        // ---------- 3) Lançador (shooter) ----------
        // Gatilho direito apertado = flywheel gira na velocidade escolhida; solto = para.
        boolean lancadorLigado = gamepad1.right_trigger >= 0.5;
        if (lancadorLigado) {
            launcher.setVelocity(velocidade);
        } else {
            launcher.setVelocity(0);
        }

        // Pronto = ligado e com a velocidade real perto da escolhida.
        boolean pronto = lancadorLigado
                && Math.abs(launcher.getVelocity() - velocidade) <= TOLERANCIA_PRONTO;

        // Gatilho esquerdo = servo empurra a bola até o flywheel (só se estiver pronto).
        windmillServo.setPower((gamepad1.left_trigger >= 0.5 && pronto) ? 1 : 0);

        // ---------- 4) Gravar / apagar ponto de calibração ----------
        if (gamepad1.a && !antA) {
            if (qtdAmostras == 0) {
                aviso = "Sem leitura de distância: ponto NÃO gravado";
            } else {
                pontos.add(new Ponto(media, velocidade));
                aviso = String.format(Locale.US, "Gravado: d=%.2f m  v=%d", media, velocidade);
            }
        }
        if (gamepad1.y && !antY && !pontos.isEmpty()) {
            pontos.remove(pontos.size() - 1);
            aviso = "Último ponto apagado";
        }

        // Guarda o estado dos botões para o próximo ciclo.
        antCima = gamepad1.dpad_up;
        antBaixo = gamepad1.dpad_down;
        antDir = gamepad1.dpad_right;
        antEsq = gamepad1.dpad_left;
        antA = gamepad1.a;
        antY = gamepad1.y;

        // ---------- 5) Telemetria (o que aparece na tela do Driver Hub) ----------

        // Diagnóstico da câmera: o que ela está enxergando.
        // CLUSTER = conjunto das 4 tags do CELL (é o que o VisaoAlvo usa).
        // tag     = uma tag solta. Se só aparecer "tag" e nunca "CLUSTER", a distância fica -1.
        List<AprilTagDetection> deteccoes = visao.getDeteccoes();
        telemetry.addData("Detecções (total)", deteccoes.size());
        int i = 0;
        for (AprilTagDetection d : deteccoes) {
            if (i++ >= 4) break;
            String tipo = (d instanceof AprilTagClusterDetection) ? "CLUSTER" : "tag";
            String range = (d.ftcPose == null) ? "sem pose"
                    : String.format(Locale.US, "range=%.2f m", d.ftcPose.range);
            telemetry.addData("  det " + i, "%s id=%d %s", tipo, d.id, range);
        }

        telemetry.addData("Distância bruta (m)", "%.2f", bruta);
        telemetry.addData("Distância média (m)", qtdAmostras == 0 ? "sem leitura"
                : String.format(Locale.US, "%.2f (%d amostras)", media, qtdAmostras));
        telemetry.addData("Ângulo (graus)", "%.1f", visao.getAngulo()); // 0 = alinhado com a tag

        telemetry.addData("Velocidade escolhida", velocidade);                    // a que você ajusta
        telemetry.addData("Velocidade real", "%.0f", launcher.getVelocity());     // a que o motor tem agora
        telemetry.addData("Lançador pronto?", pronto);

        telemetry.addData("Aviso", aviso);
        telemetry.addData("Pontos gravados", pontos.size());
        for (int k = 0; k < pontos.size(); k++) {
            Ponto p = pontos.get(k);
            telemetry.addData("  ponto " + (k + 1), "d=%.2f m  v=%d", p.dist, p.vel);
        }
        if (!pontos.isEmpty()) {
            // Linhas prontas para colar em DIST[] e VEL[] do TeleOpPrincipal.
            telemetry.addLine(montarArrays());
        }
    }

    @Override
    public void stop() {
        // Desliga tudo ao parar o OpMode.
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        visao.close();
    }

    /** Média das leituras de distância guardadas. */
/*
    private double mediaAmostras() {
        if (qtdAmostras == 0) return 0;
        double soma = 0;
        for (int k = 0; k < qtdAmostras; k++) soma += amostras[k];
        return soma / qtdAmostras;
    }

    /** Monta "DIST = {...}  VEL = {...}" ordenado por distância, para copiar no TeleOpPrincipal. */

/*
    private String montarArrays() {
        List<Ponto> ordenados = new ArrayList<>(pontos);
        Collections.sort(ordenados, new Comparator<Ponto>() {
            @Override
            public int compare(Ponto a, Ponto b) {
                return Double.compare(a.dist, b.dist);
            }
        });

        StringBuilder dist = new StringBuilder("DIST = {");
        StringBuilder vel = new StringBuilder("VEL = {");
        for (int k = 0; k < ordenados.size(); k++) {
            if (k > 0) {
                dist.append(", ");
                vel.append(", ");
            }
            dist.append(String.format(Locale.US, "%.2f", ordenados.get(k).dist));
            vel.append(ordenados.get(k).vel);
        }
        dist.append("}");
        vel.append("}");
        return dist + "  " + vel;
    }
}
*/