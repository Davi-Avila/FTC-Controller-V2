/* Copyright (c) 2022 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.autonomo;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Autonomous(name="AutoBaixo", group="Robot")
public class AutoBaixo extends LinearOpMode {

    private DcMotor   leftDrive    = null;
    private DcMotor   rightDrive   = null;
    private IMU       imu          = null;
    private DcMotorEx launcher     = null;
    private DcMotor   intake       = null;
    private Servo     servoShooter = null;
    private Servo     servoFlower  = null;

    private double headingError  = 0;
    private double targetHeading = 0;
    private double driveSpeed    = 0;
    private double turnSpeed     = 0;
    private double leftSpeed     = 0;
    private double rightSpeed    = 0;
    private int    leftTarget    = 0;
    private int    rightTarget   = 0;

    static final double COUNTS_PER_MOTOR_REV  = 537.7;    // GoBILDA 312 RPM
    static final double DRIVE_GEAR_REDUCTION  = 1.0;
    static final double WHEEL_DIAMETER_METERS = 0.1016;   // 4"
    static final double COUNTS_PER_METER      = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_METERS * Math.PI);

    static final double DRIVE_SPEED  = 0.4;
    static final double P_DRIVE_GAIN = 0.03;

    // Lançador (mesmos valores do TeleOpV2)
    final double VEL_POLEN = 1350;
    final double VEL_NECTAR = 1600;
    final double FEED_TOLERANCIA = 40;
    final double FEED_POWER = 0.7;

    final double LAUNCHER_MAX_VELOCITY = 2600;
    final double LAUNCHER_P = 10;
    final double LAUNCHER_I = 0;
    final double LAUNCHER_D = 0;
    final double LAUNCHER_F = 32767.0 / LAUNCHER_MAX_VELOCITY;

    final int LAUNCHER_REVERSE_VELOCITY = 600;
    final double REVERSE_SAFE_SPEED = 200;

    final double SERVO_POLEN_POS = 0.39;
    final double SERVO_NECTAR_POS = 0.84;
    final double SERVO_FLOWER_OFF = 1.00;

    final double TEMPO_LANCAMENTO = 5.0;   // segundos
    final double DRIVE_TIMEOUT = 3.5;      // segundos máximos por trecho

    @Override
    public void runOpMode() {

        leftDrive  = hardwareMap.get(DcMotor.class, "motorEsquerdo");
        rightDrive = hardwareMap.get(DcMotor.class, "motorDireito");
        intake = hardwareMap.get(DcMotor.class, "motorIntake");
        launcher = hardwareMap.get(DcMotorEx.class, "motorShooter");
        servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        servoFlower = hardwareMap.get(Servo.class, "servoFlower");

        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);

        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT);
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));
        servoShooter.setPosition(SERVO_POLEN_POS);
        servoFlower.setPosition(SERVO_FLOWER_OFF);

        while (opModeInInit()) {
            telemetry.addData(">", "Robot Heading = %4.0f", getHeading());
            telemetry.update();
        }

        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        imu.resetYaw();
        servoFlower.setPosition(SERVO_FLOWER_OFF);

        // 1. Pausa inicial
        sleep(7000);

        // 2. Lança os 4 PÓLEN pré-carregados
        lancar(true, TEMPO_LANCAMENTO);
        launcher.setVelocity(0);

        // 3. Anda 0,60 m para frente
        driveStraight(DRIVE_SPEED, 0.50, 0);

        // 4. Espera 2 segundos
        esperar(2.0);

        // 6. Para tudo e permanece imóvel
        moveRobot(0, 0);
        intake.setPower(0);
        launcher.setPower(0);

        telemetry.addData("Path", "Complete");
        telemetry.update();
        while (opModeIsActive()) {
            servoFlower.setPosition(SERVO_FLOWER_OFF);
            idle();
        }
    }

    /** Anda em linha reta (metros). Distância negativa = ré. */
    public void driveStraight(double maxDriveSpeed, double distance, double heading) {
        if (opModeIsActive()) {
            int moveCounts = (int)(distance * COUNTS_PER_METER);
            leftTarget = leftDrive.getCurrentPosition() + moveCounts;
            rightTarget = rightDrive.getCurrentPosition() + moveCounts;

            leftDrive.setTargetPosition(leftTarget);
            rightDrive.setTargetPosition(rightTarget);

            leftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            maxDriveSpeed = Math.abs(maxDriveSpeed);
            moveRobot(maxDriveSpeed, 0);

            ElapsedTime driveTimer = new ElapsedTime();
            while (opModeIsActive() && driveTimer.seconds() < DRIVE_TIMEOUT &&
                    (leftDrive.isBusy() && rightDrive.isBusy())) {

                turnSpeed = getSteeringCorrection(heading, P_DRIVE_GAIN);
                if (distance < 0)
                    turnSpeed *= -1.0;

                moveRobot(driveSpeed, turnSpeed);
                launcherRepouso();
                sendTelemetry();
            }

            moveRobot(0, 0);
            leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    /** Mesma lógica do right_trigger do TeleOpV2, por tempo. */
    private void lancar(boolean polen, double segundos) {
        servoShooter.setPosition(polen ? SERVO_POLEN_POS : SERVO_NECTAR_POS);
        double velocidadeAlvo = polen ? VEL_POLEN : VEL_NECTAR;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < segundos) {
            launcher.setVelocity(velocidadeAlvo);
            boolean alimentando = launcher.getVelocity() >= velocidadeAlvo - FEED_TOLERANCIA;
            intake.setPower(alimentando ? FEED_POWER : 0);

            telemetry.addData("Velocidade alvo", velocidadeAlvo);
            telemetry.addData("Velocidade launcher", launcher.getVelocity());
            telemetry.addData("Alimentando", alimentando);
            telemetry.update();
        }

        intake.setPower(0);
        launcherRepouso();
    }

    /** Reverso em repouso, igual ao TeleOpV2. Chamar continuamente. */
    private void launcherRepouso() {
        launcher.setVelocity(launcher.getVelocity() > REVERSE_SAFE_SPEED ? 0 : -LAUNCHER_REVERSE_VELOCITY);
    }

    /** Substitui sleep() mantendo o reverso ativo. */
    private void esperar(double segundos) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < segundos) {
            launcherRepouso();
            idle();
        }
    }

    public double getSteeringCorrection(double desiredHeading, double proportionalGain) {
        targetHeading = desiredHeading;
        headingError = targetHeading - getHeading();

        while (headingError > 180)  headingError -= 360;
        while (headingError <= -180) headingError += 360;

        return Range.clip(headingError * proportionalGain, -1, 1);
    }

    public void moveRobot(double drive, double turn) {
        driveSpeed = drive;
        turnSpeed  = turn;

        leftSpeed  = drive - turn;
        rightSpeed = drive + turn;

        double max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
        if (max > 1.0) {
            leftSpeed /= max;
            rightSpeed /= max;
        }

        leftDrive.setPower(leftSpeed);
        rightDrive.setPower(rightSpeed);
    }

    private void sendTelemetry() {
        telemetry.addData("Motion", "Drive Straight");
        telemetry.addData("Target Pos L:R", "%7d:%7d", leftTarget, rightTarget);
        telemetry.addData("Actual Pos L:R", "%7d:%7d", leftDrive.getCurrentPosition(),
                rightDrive.getCurrentPosition());
        telemetry.addData("Heading- Target : Current", "%5.2f : %5.0f", targetHeading, getHeading());
        telemetry.addData("Error  : Steer Pwr", "%5.1f : %5.1f", headingError, turnSpeed);
        telemetry.addData("Wheel Speeds L : R", "%5.2f : %5.2f", leftSpeed, rightSpeed);
        telemetry.update();
    }

    public double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }
}