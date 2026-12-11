package org.firstinspires.ftc.teamcode.Biobuzz.SwerveTest.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Localizer;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.RobotInitializers;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.Locale;

/**
 * Auto-tuning P si D pentru PID-urile sasiului (Forward/Strafe impreuna + Heading), direct in auto.
 *
 * Cum merge:
 *  0) Test de siguranta: miscari mici, cu putere mica, ca sa vada daca semnul PID-urilor si unitatile sunt ok.
 *  A) Translatie: Twiddle pe (P, D) comun pentru Forward si Strafe. Robotul ruleaza un set fix de pasi
 *     (drept, lateral, diagonal + rotire, pas mic) si revine mereu la origine.
 *  B) Heading: Twiddle pe (P, D) cu pasi de unghi (90, -45, 20, -5 grade), translatia tinuta la origine.
 *  C) Slow = Normal * SLOW_P_FACTOR / SLOW_D_FACTOR, verificat pe robot: daca da overshoot, creste D.
 *
 * Cost = eroare ponderata in timp (rapid) + overshoot penalizat tare (fara overshoot).
 *
 * SIGURANTA:
 *  - robotul se misca singur: pune-l in mijlocul unei zone libere. In init vezi pozitia live
 *    (impinge robotul cu mana ca sa vezi care e directia +X / +Y).
 *  - pasii merg DOAR pana la STEP_DIST de origine; tai tot daca ajunge la STEP_DIST * EXCURSION_FACTOR.
 *  - daca un candidat fuge / oscileaza / da overshoot mare, pasul e taiat si robotul revine la origine
 *    cu cele mai bune PID-uri de pana atunci si putere mica. Daca nici asta nu merge -> opreste tot.
 *  - candidatii de P si D sunt limitati la MAX_GAIN_FACTOR x fata de valorile din Chassis.Normal*.
 *  - B pe gamepad1 = opreste imediat si pastreaza cele mai bune valori gasite.
 *
 * Rezultatul e afisat pe telemetrie, in logcat (tag AutoTuneChassis) si salvat in
 * /sdcard/FIRST/chassis_pid_autotune.txt, in formatul din Chassis.java (de copiat direct).
 */
@TeleOp(name = "AutoTuneChassisPID", group = "Tuning")
@Config
public class AutoTuneChassisPIDS extends LinearOpMode {

    // ---------------- Siguranta ----------------
    // Unitatile sunt cele din Localizer (aceleasi ca Chassis.target / x,y din TestSwervePathing).
    public static double STEP_DIST = 300;          // distanta pasului mare. Verifica unitatile!
    public static double EXCURSION_FACTOR = 1.5;   // taie daca distanta fata de origine > STEP_DIST * asta
    public static double POWER_CAP = 0.7;          // putere maxima in timpul tuning-ului
    public static double HOME_POWER_CAP = 0.35;    // putere la revenirea la origine / test de siguranta
    public static double RUNAWAY_FRAC = 0.3;       // fuga / overshoot > 30% din pas -> taie pasul
    public static double HEAD_RUNAWAY_DEG = 30;
    public static double HOME_TIMEOUT_S = 4;
    public static double COUNTDOWN_S = 3;
    public static double MAX_GAIN_FACTOR = 4;      // P si D raman in [seed/4, seed*4]

    // ---------------- Cost ----------------
    public static double TOL_POS = 5;              // sub asta eroarea conteaza 0 (la fel ca deadband-ul din Chassis)
    public static double TOL_HEAD_DEG = 1;
    public static double W_OVERSHOOT = 3;
    public static double W_OVERSHOOT_HARD = 30;   // penalizare in plus peste OS_LIMIT_FRAC
    public static double OS_LIMIT_FRAC = 0.03;     // overshoot acceptat: 3% din pas
    public static double UNSTABLE_PENALTY = 50;
    public static double TRANS_STEP_TIME_S = 1.3;
    public static double HEAD_STEP_TIME_S = 1.0;
    public static int MAX_TRIALS_PER_PHASE = 25;
    public static double CONVERGED_LOG_STEP = 0.05;

    // ---------------- Slow ----------------
    public static double SLOW_P_FACTOR = 0.5;
    public static double SLOW_D_FACTOR = 0.7;      // ~0.7 = sqrt(0.5): pastreaza amortizarea cand P se injumatateste

    public static boolean TUNE_TRANSLATION = true;
    public static boolean TUNE_HEADING = true;

    // {factor X, factor Y (se inmultesc cu STEP_DIST), heading in grade}
    private static final double[][] TRANS_PATTERN = {
            {1, 0, 0}, {0, 0, 0}, {0, 1, 0}, {0, 0, 0},
            {0.7, 0.7, 45}, {0, 0, 0}, {0.2, 0, 0}, {0, 0, 0}};
    private static final double[][] HEAD_PATTERN = {
            {0, 0, 90}, {0, 0, 0}, {0, 0, -45}, {0, 0, 0},
            {0, 0, 20}, {0, 0, 0}, {0, 0, -5}, {0, 0, 0}};

    private static final String TAG = "AutoTuneChassis";

    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private double now, dt, lastTime, loopMsAvg;
    private boolean aborted = false;
    private String fatal = null;
    private String phaseName = "init";
    private String gainsInfo = "";
    private int trialNo = 0;
    private double lastCost = Double.NaN;
    private double capNow = 0.7;
    private double trialOs = 0;

    // semne + seed-uri (din Chassis.Normal*)
    private double sgnT = -1, sgnH = -1, iT = 0, iH = 0;
    private double seedTP, seedTD, seedHP, seedHD;

    // rezultate (valori pozitive; semnul se aplica la aplicare / raport)
    private double transP, transD, headP, headD;
    private double slowTP = -1, slowTD = -1, slowHP = -1, slowHD = -1;

    private static class StepResult {
        double cost = 0, osFrac = 0;
        boolean cut = false;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        RobotInitializers.InitializeFull(hardwareMap);
        readSeeds();
        setGains(false, transP, transD);
        setGains(true, headP, headD);

        // ---------- Init: arata pozitia live ----------
        while (!isStarted() && !isStopRequested()) {
            Localizer.Update();
            RobotInitializers.clearCache();
            SparkFunOTOS.Pose2D p = Localizer.getCurrentPosition();
            telemetry.addLine("Robotul se va misca SINGUR. Zona libera in jurul lui, pe toate partile:");
            telemetry.addData("  minim", "%.0f (unitati Localizer)", STEP_DIST * EXCURSION_FACTOR);
            telemetry.addLine("Impinge robotul cu mana ca sa vezi directia +X / +Y.");
            telemetry.addData("Pozitie", "x=%.1f y=%.1f h=%.1f grade", p.x, p.y, Math.toDegrees(p.h));
            telemetry.addData("Seed translatie", "P=%.5f D=%.6f", seedTP, seedTD);
            telemetry.addData("Seed heading", "P=%.5f D=%.6f", seedHP, seedHD);
            telemetry.addLine("START = incepe. B = opreste oricand si pastreaza cele mai bune valori.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        Localizer.setPosition(new SparkFunOTOS.Pose2D(0, 0, 0));
        clock.reset();
        lastTime = 0;
        RobotInitializers.clearCache();

        // ---------- Numaratoare inversa ----------
        double c0 = now;
        while (tick() && now - c0 < COUNTDOWN_S) {
            phaseName = String.format(Locale.US, "PORNESTE IN %.1f s - departeaza-te de robot! (B = anuleaza)",
                    COUNTDOWN_S - (now - c0));
            stopRobot();
        }

        // ---------- Faza 0: test de siguranta ----------
        if (!stopped()) sanityCheck();

        // ---------- Faza A / B ----------
        if (!stopped() && TUNE_TRANSLATION) runPhase(false);
        if (!stopped() && TUNE_HEADING) runPhase(true);

        // ---------- Faza C: slow ----------
        if (!stopped()) verifySlow();

        // ---------- Gata ----------
        stopRobot();
        String status;
        if (fatal != null) status = "OPRIT: " + fatal;
        else if (aborted) status = "oprit (B) - valori cele mai bune pana acum";
        else status = "GATA";
        phaseName = status;

        String report = buildReport(status);
        RobotLog.ii(TAG, report);
        saveReport(report);

        while (opModeIsActive()) {
            Localizer.Update();
            RobotInitializers.clearCache();
            stopRobot();
            if (telemetryTimer.milliseconds() > 250) {
                telemetryTimer.reset();
                telemetry.addLine(status);
                telemetry.addLine(report);
                telemetry.addLine("Salvat si in /sdcard/FIRST/chassis_pid_autotune.txt");
                telemetry.update();
            }
        }
        stopRobot();
    }

    // =====================================================================================
    private void readSeeds() {
        PIDCoefficients nf = Chassis.NormalForward, nh = Chassis.NormalHeading;
        sgnT = nf.p > 0 ? 1 : -1;   // conventia voastra: castigurile sunt negative
        sgnH = nh.p > 0 ? 1 : -1;
        iT = nf.i;
        iH = nh.i;
        seedTP = Math.max(Math.abs(nf.p), 1e-5);
        seedTD = Math.max(Math.abs(nf.d), 1e-6);
        seedHP = Math.max(Math.abs(nh.p), 1e-5);
        seedHD = Math.max(Math.abs(nh.d), 1e-6);
        transP = seedTP; transD = seedTD;
        headP = seedHP; headD = seedHD;
    }

    private boolean stopped() {
        return !opModeIsActive() || aborted || fatal != null;
    }

    private void fail(String msg) {
        fatal = msg;
        RobotLog.ee(TAG, msg);
        stopRobot();
    }

    private void stopRobot() {
        Chassis.kinematics.set(0, 0, 0);
        Chassis.kinematics.updatePods();
    }

    /** O iteratie de loop, la fel de "grea" ca in auto. Returneaza false daca trebuie oprit tot. */
    private boolean tick() {
        Localizer.Update();
        RobotInitializers.clearCache();

        now = clock.seconds();
        dt = now - lastTime;
        lastTime = now;
        loopMsAvg = loopMsAvg == 0 ? dt * 1000 : loopMsAvg * 0.95 + dt * 1000 * 0.05;

        if (gamepad1.b) aborted = true;

        if (telemetryTimer.milliseconds() > 150) {
            telemetryTimer.reset();
            SparkFunOTOS.Pose2D p = Localizer.getCurrentPosition();
            telemetry.addData("Faza", phaseName);
            telemetry.addData("Trial", "%d / %d", trialNo, MAX_TRIALS_PER_PHASE);
            telemetry.addData("Gains curente", gainsInfo);
            telemetry.addData("Ultimul cost", "%.4f", lastCost);
            telemetry.addData("Pozitie", "x=%.1f y=%.1f h=%.1f", p.x, p.y, Math.toDegrees(p.h));
            telemetry.addData("Loop", "%.1f ms (%.0f Hz)", loopMsAvg, 1000.0 / Math.max(loopMsAvg, 0.1));
            if (fatal != null) telemetry.addLine("EROARE: " + fatal);
            telemetry.addLine("B = stop si pastreaza cele mai bune valori");
            telemetry.update();
        }
        return opModeIsActive() && !aborted && fatal == null;
    }

    // =====================================================================================
    // Control: aceeasi matematica ca in Chassis.Update(), fara deadband (costul are toleranta lui)
    // si cu plafon de putere.
    private void drive(double tx, double ty, double th) {
        Chassis.kinematics.updatePods();
        SparkFunOTOS.Pose2D cur = Localizer.getCurrentPosition();
        double nx = tx - cur.x;
        double ny = ty - cur.y;
        double h = cur.h;
        while (h < 0) h += Math.PI * 2;
        while (h > 2 * Math.PI) h -= Math.PI * 2;
        double errX = Math.cos(h) * nx + Math.sin(h) * ny;
        double errY = Math.sin(h) * nx - Math.cos(h) * ny;
        double errH = Localizer.normalizeRadians(th - cur.h);

        double xP = Chassis.Strafe.calculatePower(errX);
        double yP = Chassis.Forward.calculatePower(errY);
        double zP = Chassis.Heading.calculatePower(errH);

        double vx = -xP, vy = -yP;
        double m = Math.hypot(vx, vy);
        if (m > capNow) {
            vx *= capNow / m;
            vy *= capNow / m;
        }
        zP = Math.max(-capNow, Math.min(capNow, zP));
        Chassis.kinematics.set(vx, vy, zP);
    }

    private void setGains(boolean heading, double p, double d) {
        if (heading) {
            Chassis.Heading.setPidCoefficients(new PIDCoefficients(sgnH * p, iH, sgnH * d));
        } else {
            Chassis.Forward.setPidCoefficients(new PIDCoefficients(sgnT * p, iT, sgnT * d));
            Chassis.Strafe.setPidCoefficients(new PIDCoefficients(sgnT * p, iT, sgnT * d));
        }
        gainsInfo = String.format(Locale.US, "%s P=%.5f D=%.6f", heading ? "HEAD" : "TRANS", p, d);
    }

    /** Transforma punctul din spatiul log al Twiddle in (P, D) limitati in jurul seed-ului. */
    private double[] pd(boolean heading, double[] x) {
        double sp = heading ? seedHP : seedTP;
        double sd = heading ? seedHD : seedTD;
        double p = Math.min(Math.max(Math.exp(x[0]), sp / MAX_GAIN_FACTOR), sp * MAX_GAIN_FACTOR);
        double d = Math.min(Math.max(Math.exp(x[1]), sd / MAX_GAIN_FACTOR), sd * MAX_GAIN_FACTOR);
        return new double[]{p, d};
    }

    // =====================================================================================
    private void sanityCheck() {
        phaseName = "test de siguranta (miscari mici, putere mica)";
        capNow = HOME_POWER_CAP;
        setGains(false, transP, transD);
        setGains(true, headP, headD);

        StepResult a = runStep(false, 0.25 * STEP_DIST, 0, 0, 1.2);
        if (stopped()) { capNow = POWER_CAP; return; }
        if (a.cut) {
            fail("Test de siguranta picat (translatie): robotul fuge sau oscileaza cu PID-urile actuale. "
                    + "Verifica semnul PID-urilor din Chassis si unitatile pentru STEP_DIST.");
            return;
        }
        goHome(false, transP, transD);
        if (stopped()) { capNow = POWER_CAP; return; }

        StepResult b = runStep(true, 0, 0, Math.toRadians(25), 1.0);
        if (stopped()) { capNow = POWER_CAP; return; }
        if (b.cut) {
            fail("Test de siguranta picat (heading): robotul se roteste gresit. Verifica semnul PID-ului de heading.");
            return;
        }
        goHome(true, headP, headD);
        capNow = POWER_CAP;
    }

    private void runPhase(boolean heading) {
        phaseName = heading ? "B: PID heading" : "A: PID translatie (Forward + Strafe)";
        double sp = heading ? seedHP : seedTP;
        double sd = heading ? seedHD : seedTD;
        double[][] pattern = heading ? HEAD_PATTERN : TRANS_PATTERN;
        capNow = POWER_CAP;

        ArrayList<double[]> seeds = new ArrayList<>();
        seeds.add(log(sp, sd));
        seeds.add(log(sp * 1.3, sd * 1.3));
        Twiddle opt = new Twiddle(seeds, 0.4);

        trialNo = 0;
        while (trialNo < MAX_TRIALS_PER_PHASE && !opt.done && !stopped()) {
            double[] g = pd(heading, opt.candidate());
            double[] safe = pd(heading, opt.best());
            setGains(heading, g[0], g[1]);

            double cost = runTrial(heading, pattern, safe);
            if (stopped()) break;   // trial incomplet -> nu se raporteaza

            lastCost = cost;
            opt.report(cost);
            trialNo++;
        }

        double[] best = pd(heading, opt.best());
        if (heading) { headP = best[0]; headD = best[1]; }
        else { transP = best[0]; transD = best[1]; }
        setGains(heading, best[0], best[1]);
    }

    private void verifySlow() {
        phaseName = "C: verificare PID slow";
        capNow = POWER_CAP;
        for (int g = 0; g < 2 && !stopped(); g++) {
            boolean heading = g == 1;
            if (heading ? !TUNE_HEADING : !TUNE_TRANSLATION) continue;
            double[][] pattern = heading ? HEAD_PATTERN : TRANS_PATTERN;
            double nP = heading ? headP : transP;
            double nD = heading ? headD : transD;
            double sP = nP * SLOW_P_FACTOR;
            double sD = nD * SLOW_D_FACTOR;

            for (int k = 0; k < 4 && !stopped(); k++) {
                setGains(heading, sP, sD);
                runTrial(heading, pattern, new double[]{nP, nD});
                if (stopped()) break;
                if (trialOs <= OS_LIMIT_FRAC) break;
                sD *= 1.25;   // overshoot la slow -> mai mult D
            }
            if (heading) { slowHP = sP; slowHD = sD; }
            else { slowTP = sP; slowTD = sD; }
            setGains(heading, nP, nD);
        }
    }

    // =====================================================================================
    /** Un trial = tot setul de pasi. Daca un pas e taiat, robotul revine acasa cu gain-urile "safe". */
    private double runTrial(boolean heading, double[][] pattern, double[] safe) {
        double total = 0;
        trialOs = 0;
        for (double[] st : pattern) {
            StepResult r = runStep(heading, st[0] * STEP_DIST, st[1] * STEP_DIST, Math.toRadians(st[2]),
                    heading ? HEAD_STEP_TIME_S : TRANS_STEP_TIME_S);
            if (stopped()) return total;
            total += r.cost;
            trialOs = Math.max(trialOs, r.osFrac);
            if (r.cut) {
                total += UNSTABLE_PENALTY;
                trialOs = Math.max(trialOs, 1);
                goHome(heading, safe[0], safe[1]);   // trial-ul urmator isi pune din nou gain-urile lui
                break;
            }
        }
        return total;
    }

    private StepResult runStep(boolean heading, double tx, double ty, double th, double dur) {
        StepResult r = new StepResult();
        SparkFunOTOS.Pose2D s = Localizer.getCurrentPosition();

        double tol = heading ? Math.toRadians(TOL_HEAD_DEG) : TOL_POS;
        double n = Math.hypot(tx - s.x, ty - s.y);
        double dirx = n > 1e-6 ? (tx - s.x) / n : 0;
        double diry = n > 1e-6 ? (ty - s.y) / n : 0;
        double eh0 = Localizer.normalizeRadians(th - s.h);
        double dirh = Math.signum(eh0);
        double e0 = heading ? Math.abs(eh0) : n;
        double size = Math.max(e0, 2 * tol);
        double maxExcursion = STEP_DIST * EXCURSION_FACTOR;

        Chassis.setTargetPosition(new SparkFunOTOS.Pose2D(tx, ty, th));

        double t0 = now;
        double os = 0;
        while (tick()) {
            double ts = now - t0;
            SparkFunOTOS.Pose2D c = Localizer.getCurrentPosition();
            double ex = tx - c.x, ey = ty - c.y;
            double eh = Localizer.normalizeRadians(th - c.h);

            double err, along;
            if (heading) {
                err = Math.abs(eh);
                along = dirh * eh;           // pozitiv = mai are de mers, negativ = overshoot
            } else {
                err = Math.hypot(ex, ey);
                along = ex * dirx + ey * diry;
            }

            // ---- siguranta ----
            boolean runaway = err > size * (1 + RUNAWAY_FRAC) + 3 * tol
                    || -along > RUNAWAY_FRAC * size + 3 * tol
                    || Math.abs(eh) > Math.abs(eh0) + Math.toRadians(HEAD_RUNAWAY_DEG)
                    || Math.hypot(c.x, c.y) > maxExcursion;
            if (runaway) {
                r.cut = true;
                stopRobot();
                break;
            }

            drive(tx, ty, th);

            // ---- cost ----
            r.cost += Math.max(0, err - tol) / size * (0.2 + ts) * Math.min(dt, 0.05);
            os = Math.max(os, -along);

            if (ts >= dur) break;
        }
        if (!r.cut) {
            r.osFrac = os / size;
            r.cost += W_OVERSHOOT * Math.max(0, os - tol) / size
                    + W_OVERSHOOT_HARD * Math.max(0, r.osFrac - OS_LIMIT_FRAC);
        }
        return r;
    }

    /** Revine la (0,0,0) cu gain-uri sigure si putere mica. Daca nu reuseste -> opreste tot. */
    private void goHome(boolean heading, double p, double d) {
        double keepCap = capNow;
        capNow = HOME_POWER_CAP;
        // grupul testat primeste gain-urile sigure (p, d); celalalt grup ramane pe valorile lui curente
        if (heading) {
            setGains(false, transP, transD);
            setGains(true, p, d);
        } else {
            setGains(false, p, d);
            setGains(true, headP, headD);
        }

        Chassis.setTargetPosition(new SparkFunOTOS.Pose2D(0, 0, 0));
        SparkFunOTOS.Pose2D s = Localizer.getCurrentPosition();
        double d0 = Math.hypot(s.x, s.y);
        double h0 = Math.abs(Localizer.normalizeRadians(-s.h));
        double t0 = now, settledSince = -1;

        while (tick()) {
            SparkFunOTOS.Pose2D c = Localizer.getCurrentPosition();
            double dist = Math.hypot(c.x, c.y);
            double hh = Math.abs(Localizer.normalizeRadians(-c.h));

            if (dist > d0 + RUNAWAY_FRAC * STEP_DIST || hh > h0 + Math.toRadians(60)) {
                fail("Nu pot readuce robotul la origine (fuge). Opresc tot.");
                break;
            }
            if (now - t0 > HOME_TIMEOUT_S) {
                fail("Revenirea la origine a durat prea mult. Opresc tot.");
                break;
            }
            if (dist < 3 * TOL_POS && hh < Math.toRadians(3 * TOL_HEAD_DEG)) {
                if (settledSince < 0) settledSince = now;
                if (now - settledSince > 0.3) break;
            } else {
                settledSince = -1;
            }
            drive(0, 0, 0);
        }
        stopRobot();
        capNow = keepCap;
    }

    // =====================================================================================
    private String buildReport(String status) {
        double stP = slowTP > 0 ? slowTP : transP * SLOW_P_FACTOR;
        double stD = slowTD > 0 ? slowTD : transD * SLOW_D_FACTOR;
        double shP = slowHP > 0 ? slowHP : headP * SLOW_P_FACTOR;
        double shD = slowHD > 0 ? slowHD : headD * SLOW_D_FACTOR;

        StringBuilder sb = new StringBuilder();
        sb.append("// ").append(status).append('\n');
        sb.append(line("NormalStrafe", sgnT * transP, iT, sgnT * transD)).append(",\n");
        sb.append(line("NormalForward", sgnT * transP, iT, sgnT * transD)).append(",\n");
        sb.append(line("NormalHeading", sgnH * headP, iH, sgnH * headD)).append(",\n");
        sb.append(line("SlowStrafe", sgnT * stP, iT, sgnT * stD)).append(",\n");
        sb.append(line("SlowForward", sgnT * stP, iT, sgnT * stD)).append(",\n");
        sb.append(line("SlowHeading", sgnH * shP, iH, sgnH * shD)).append(";");
        return sb.toString();
    }

    private static String line(String name, double p, double i, double d) {
        return String.format(Locale.US, "%s = new PIDCoefficients(%.6f, %.6f, %.7f)", name, p, i, d);
    }

    private void saveReport(String text) {
        try {
            FileWriter w = new FileWriter("/sdcard/FIRST/chassis_pid_autotune.txt");
            w.write(text);
            w.close();
        } catch (Exception e) {
            RobotLog.ww(TAG, "Nu am putut salva fisierul: " + e.getMessage());
        }
    }

    // =====================================================================================
    /**
     * Twiddle (coordinate descent) in spatiu log: x = [ln P, ln D].
     * Pasii sunt multiplicativi, deci merge si pentru D ~ 0.0001 si pentru P ~ 0.01.
     * Re-evalueaza periodic cel mai bun punct ca un trial "norocos" sa nu blocheze cautarea.
     */
    static class Twiddle {
        static final int SEED = 0, PLUS = 1, MINUS = 2, REEVAL = 3;
        static final double GROW = 1.3, SHRINK = 0.6;

        final ArrayList<double[]> seeds;
        double[] x;
        final double[] dx;
        double bestCost = Double.POSITIVE_INFINITY;
        int state = SEED, i = 0, seedIdx = 0;
        boolean done = false;

        Twiddle(ArrayList<double[]> seeds, double initialStep) {
            this.seeds = seeds;
            x = seeds.get(0).clone();
            dx = new double[x.length];
            for (int k = 0; k < dx.length; k++) dx[k] = initialStep;
        }

        double[] candidate() {
            double[] c = x.clone();
            if (state == SEED) return seeds.get(seedIdx).clone();
            if (state == PLUS) c[i] += dx[i];
            if (state == MINUS) c[i] -= dx[i];
            return c;
        }

        void report(double cost) {
            switch (state) {
                case SEED:
                    if (cost < bestCost) { bestCost = cost; x = seeds.get(seedIdx).clone(); }
                    seedIdx++;
                    if (seedIdx >= seeds.size()) state = PLUS;
                    break;
                case PLUS:
                    if (cost < bestCost) {
                        bestCost = cost; x[i] += dx[i]; dx[i] *= GROW; advance();
                    } else state = MINUS;
                    break;
                case MINUS:
                    if (cost < bestCost) {
                        bestCost = cost; x[i] -= dx[i]; dx[i] *= GROW;
                    } else dx[i] *= SHRINK;
                    advance();
                    break;
                case REEVAL:
                    bestCost = 0.5 * (bestCost + cost);
                    state = PLUS;
                    break;
            }
        }

        private void advance() {
            i++;
            if (i >= x.length) {
                i = 0;
                if (maxStep() < CONVERGED_LOG_STEP) { done = true; return; }
                state = REEVAL;
            } else state = PLUS;
        }

        double maxStep() {
            double m = 0;
            for (double d : dx) m = Math.max(m, d);
            return m;
        }

        double[] best() { return x.clone(); }
    }

    private static double[] log(double p, double d) {
        return new double[]{Math.log(Math.max(p, 1e-6)), Math.log(Math.max(d, 1e-7))};
    }
}