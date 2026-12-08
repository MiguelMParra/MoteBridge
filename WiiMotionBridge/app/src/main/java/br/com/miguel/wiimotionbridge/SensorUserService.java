package br.com.miguel.wiimotionbridge;

import android.os.SystemClock;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Wii MotionPlus + accelerometer bridge for StormVR.
 * Discovers input devices by their reported names; event numbers are never fixed.
 */
public class SensorUserService extends ISensorService.Stub {
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int MAGIC_KBQ1 = 0x3151424B;
    private static final int PACKET_SIZE = 46;

    private static final float GYRO_UNITS_PER_DPS = 167.564f;
    private static final float DEG_TO_RAD = (float) (Math.PI / 180.0);

    private static final long CALIBRATION_MS = 3000L;
    private static final long SEND_INTERVAL_MS = 10L;
    private static final float MAX_DT = 0.04f;
    private static final float DEAD_ZONE_DPS = 0.35f;
    private static final float GYRO_FILTER_TAU = 0.025f;
    private static final float ACCEL_CORRECTION_GAIN = 1.8f;
    private static final float ACCEL_MIN_RATIO = 0.72f;
    private static final float ACCEL_MAX_RATIO = 1.28f;

    // Test mode: convert angular velocity directly into the right-stick axes.
    private static final float ANALOG_GAIN = 10.0f;
    private static final int ANALOG_CENTER = 2048;
    private static final int ANALOG_MAX = 4095;

    private static final Pattern EVENT_PATH = Pattern.compile("(/dev/input/event\\d+)");
    private static final Pattern NAME_LINE = Pattern.compile("name:\\s*\"([^\"]+)\"");
    private static final Pattern GYRO_EVENT = Pattern.compile(
            "EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)");
    private static final Pattern ACCEL_EVENT = Pattern.compile(
            "EV_ABS\\s+ABS_(AX|AY|AZ|X|Y|Z)\\s+([0-9a-fA-F]+)");

    private volatile boolean running;
    private volatile Process motionProcess;
    private volatile Process accelProcess;
    private Thread discoveryThread;
    private Thread motionThread;
    private Thread accelThread;
    private Thread orientationThread;

    private volatile String motionDevice = "";
    private volatile String accelDevice = "";
    private volatile String status = "Aguardando controle";

    private volatile int rx, ry, rz;
    private volatile int ax, ay, az;
    private volatile long lastAccelNs;

    private double sumRx, sumRy, sumRz;
    private int countRx, countRy, countRz;
    private float biasRx, biasRy, biasRz;
    private volatile boolean calibrated;
    private long calibrationStartNs;

    // Accel axes are mapped to the MotionPlus body axes: roll, pitch, yaw.
    // From the physical tests: AZ responds to roll, AY to pitch, AX to yaw.
    // Negate the swapped yaw axis to keep a right-handed coordinate frame.
    private double sumGravityX, sumGravityY, sumGravityZ, sumGravityMagnitude;
    private int gravitySamples;
    private float gravityWorldX, gravityWorldY, gravityWorldZ;
    private float gravityMagnitude;
    private volatile boolean gravityCalibrated;

    private float filteredWx, filteredWy, filteredWz;
    private volatile float qW = 1f, qX, qY, qZ;
    private volatile int sequence;
    private volatile int analogX = ANALOG_CENTER;
    private volatile int analogY = ANALOG_CENTER;

    public SensorUserService() { super(); }

    @Override
    public synchronized void startReading() {
        if (running) return;
        running = true;
        motionDevice = "";
        accelDevice = "";
        rx = ry = rz = 0;
        ax = ay = az = 0;
        lastAccelNs = 0L;
        sumRx = sumRy = sumRz = 0.0;
        countRx = countRy = countRz = 0;
        biasRx = biasRy = biasRz = 0f;
        sumGravityX = sumGravityY = sumGravityZ = sumGravityMagnitude = 0.0;
        gravitySamples = 0;
        gravityWorldX = gravityWorldY = gravityWorldZ = 0f;
        gravityMagnitude = 0f;
        gravityCalibrated = false;
        calibrated = false;
        filteredWx = filteredWy = filteredWz = 0f;
        qW = 1f;
        qX = qY = qZ = 0f;
        sequence = 0;
        analogX = analogY = ANALOG_CENTER;
        calibrationStartNs = SystemClock.elapsedRealtimeNanos();
        status = "TESTE ANALOGICO: procurando MotionPlus e acelerometro";

        discoveryThread = new Thread(this::discoverAndStartReaders, "WiiMotion-Discovery");
        discoveryThread.start();
        orientationThread = new Thread(this::sendOrientation, "WiiMotion-UDP");
        orientationThread.start();
    }

    private static final class InputDevice {
        final String path;
        final String name;
        InputDevice(String path, String name) { this.path = path; this.name = name; }
    }

    private List<InputDevice> listInputDevices() throws Exception {
        List<InputDevice> devices = new ArrayList<>();
        Process p = new ProcessBuilder("/system/bin/getevent", "-lp")
                .redirectErrorStream(true).start();
        try (BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream()))) {
            String currentPath = null;
            String line;
            while (running && (line = r.readLine()) != null) {
                Matcher pathMatcher = EVENT_PATH.matcher(line);
                if (pathMatcher.find()) {
                    currentPath = pathMatcher.group(1);
                    continue;
                }
                Matcher nameMatcher = NAME_LINE.matcher(line);
                if (nameMatcher.find() && currentPath != null) {
                    devices.add(new InputDevice(currentPath, nameMatcher.group(1)));
                    currentPath = null;
                }
            }
        } finally {
            p.destroy();
        }
        return devices;
    }

    private void discoverAndStartReaders() {
        try {
            List<InputDevice> devices = listInputDevices();
            InputDevice bestAccel = null;
            InputDevice fallbackAccel = null;
            int bestAccelScore = 0;
            int fallbackAccelCount = 0;

            for (InputDevice d : devices) {
                String n = d.name.toLowerCase(Locale.ROOT);
                if (motionDevice.isEmpty() && n.contains("motion") && n.contains("plus")) {
                    motionDevice = d.path;
                }

                if (n.contains("accelerometer")) {
                    fallbackAccel = d;
                    fallbackAccelCount++;
                    // Prefer an explicitly named Wii/Nintendo sensor over generic/phone sensors.
                    int score = (n.contains("wii") || n.contains("nintendo")) ? 2 :
                            (n.contains("remote") ? 1 : 0);
                    if (score > bestAccelScore) {
                        bestAccel = d;
                        bestAccelScore = score;
                    }
                }
            }

            if (bestAccel != null) {
                accelDevice = bestAccel.path;
            } else if (fallbackAccelCount == 1 && fallbackAccel != null) {
                // Safe fallback only when there is exactly one accelerometer device.
                accelDevice = fallbackAccel.path;
            }
            if (motionDevice.isEmpty()) {
                status = "MotionPlus nao encontrado pelo nome";
                return;
            }

            synchronized (this) {
                calibrationStartNs = SystemClock.elapsedRealtimeNanos();
                sumRx = sumRy = sumRz = 0.0;
                countRx = countRy = countRz = 0;
                sumGravityX = sumGravityY = sumGravityZ = sumGravityMagnitude = 0.0;
                gravitySamples = 0;
                calibrated = false;
                gravityCalibrated = false;
            }

            if (accelDevice.isEmpty()) {
                status = "MotionPlus encontrado; acelerometro do Wii Remote nao identificado";
            } else {
                status = "Sensores encontrados; mantenha o Wii Remote parado para calibrar";
                accelThread = new Thread(() -> readAccelerometer(accelDevice), "WiiMotion-Accelerometer");
                accelThread.start();
            }
            motionThread = new Thread(() -> readMotion(motionDevice), "WiiMotion-Gyro");
            motionThread.start();
        } catch (Exception e) {
            if (running) status = "Erro ao procurar sensores: " + e.getMessage();
        }
    }

    private void readMotion(String device) {
        Process p = null;
        try {
            p = new ProcessBuilder("/system/bin/getevent", "-lt", device)
                    .redirectErrorStream(true).start();
            motionProcess = p;
            try (BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream()))) {
                String line;
                while (running && (line = r.readLine()) != null) {
                    Matcher m = GYRO_EVENT.matcher(line);
                    if (!m.find()) continue;
                    int value = parseHex(m.group(2));
                    synchronized (this) {
                        switch (m.group(1)) {
                            case "RX": rx = value; if (!calibrated) { sumRx += value; countRx++; } break;
                            case "RY": ry = value; if (!calibrated) { sumRy += value; countRy++; } break;
                            case "RZ": rz = value; if (!calibrated) { sumRz += value; countRz++; } break;
                        }
                        finishCalibrationIfReady();
                    }
                }
            }
            if (running) status = "Leitura do MotionPlus encerrada";
        } catch (Exception e) {
            if (running) status = "Erro no MotionPlus: " + e.getMessage();
        } finally {
            if (p != null) p.destroy();
            if (motionProcess == p) motionProcess = null;
        }
    }

    private void readAccelerometer(String device) {
        Process p = null;
        try {
            p = new ProcessBuilder("/system/bin/getevent", "-lt", device)
                    .redirectErrorStream(true).start();
            accelProcess = p;
            try (BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream()))) {
                String line;
                while (running && (line = r.readLine()) != null) {
                    Matcher m = ACCEL_EVENT.matcher(line);
                    if (!m.find()) continue;
                    int value = parseHex(m.group(2));
                    synchronized (this) {
                        switch (m.group(1)) {
                            case "X": case "AX": ax = value; break;
                            case "Y": case "AY": ay = value; break;
                            case "Z": case "AZ": az = value; break;
                        }
                        lastAccelNs = SystemClock.elapsedRealtimeNanos();
                        collectGravityCalibration();
                    }
                }
            }
        } catch (Exception e) {
            if (running) status = "Erro no acelerometro: " + e.getMessage();
        } finally {
            if (p != null) p.destroy();
            if (accelProcess == p) accelProcess = null;
        }
    }

    private static int parseHex(String value) { return (int) Long.parseLong(value, 16); }

    // Map the measured accelerometer axes to the three MotionPlus body axes.
    private void getMappedAcceleration(float[] out) {
        out[0] = az; // roll axis
        out[1] = ay; // pitch axis
        out[2] = -ax; // yaw axis (sign corrected for right-handed frame)
    }

    private synchronized void collectGravityCalibration() {
        if (gravityCalibrated) return;
        float[] a = new float[3];
        getMappedAcceleration(a);
        double mag = Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        if (mag < 1.0) return;
        sumGravityX += a[0] / mag;
        sumGravityY += a[1] / mag;
        sumGravityZ += a[2] / mag;
        sumGravityMagnitude += mag;
        gravitySamples++;
        long elapsedMs = (SystemClock.elapsedRealtimeNanos() - calibrationStartNs) / 1_000_000L;
        if (elapsedMs >= CALIBRATION_MS && gravitySamples >= 10) {
            float gx = (float) (sumGravityX / gravitySamples);
            float gy = (float) (sumGravityY / gravitySamples);
            float gz = (float) (sumGravityZ / gravitySamples);
            float n = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
            if (n > 0.01f) {
                gravityWorldX = gx / n;
                gravityWorldY = gy / n;
                gravityWorldZ = gz / n;
                gravityMagnitude = (float) (sumGravityMagnitude / gravitySamples);
                gravityCalibrated = true;
                if (calibrated) status = "Calibrado; gyro + acelerometro ativos";
            }
        }
    }

    private synchronized void finishCalibrationIfReady() {
        if (calibrated) return;
        long elapsedMs = (SystemClock.elapsedRealtimeNanos() - calibrationStartNs) / 1_000_000L;
        if (elapsedMs < CALIBRATION_MS) return;
        if (countRx == 0 || countRy == 0 || countRz == 0) {
            status = "Calibracao incompleta: aguardando RX/RY/RZ";
            return;
        }
        biasRx = (float) (sumRx / countRx);
        biasRy = (float) (sumRy / countRy);
        biasRz = (float) (sumRz / countRz);
        calibrated = true;
        status = "TESTE ANALOGICO ativo; RX=mira horizontal, RZ=mira vertical";
    }

    private void sendOrientation() {
        try (DatagramSocket socket = new DatagramSocket()) {
            InetAddress destination = InetAddress.getByName(TARGET_IP);
            ByteBuffer packet = ByteBuffer.allocate(PACKET_SIZE).order(ByteOrder.LITTLE_ENDIAN);
            long lastNs = SystemClock.elapsedRealtimeNanos();
            while (running) {
                long nowNs = SystemClock.elapsedRealtimeNanos();
                float dt = (nowNs - lastNs) / 1_000_000_000f;
                lastNs = nowNs;
                if (calibrated && dt > 0f && dt <= MAX_DT) {
                    updateAnalogStick();
                    writePacket(packet, destination, socket);
                }
                Thread.sleep(SEND_INTERVAL_MS);
            }
        } catch (InterruptedException ignored) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
            if (running) status = "Erro UDP: " + e.getMessage();
        }
    }

    /**
     * TEST MODE: use gyro angular velocity as a virtual right analog stick.
     * Horizontal = yaw (RX); vertical = pitch (RZ). Roll is ignored.
     * The stick returns to center whenever the controller stops rotating.
     */
    private synchronized void updateAnalogStick() {
        float rawPitch = (rz - biasRz) / GYRO_UNITS_PER_DPS;
        float rawYaw = (rx - biasRx) / GYRO_UNITS_PER_DPS;

        // Reuse the low-pass filter to reduce small sensor fluctuations.
        // filteredWy stores pitch speed and filteredWz stores yaw speed.
        float alpha = SEND_INTERVAL_MS / (GYRO_FILTER_TAU * 1000f + SEND_INTERVAL_MS);
        filteredWy += (rawPitch - filteredWy) * alpha;
        filteredWz += (rawYaw - filteredWz) * alpha;

        float pitch = deadZone(filteredWy);
        float yaw = deadZone(filteredWz);

        analogX = Math.round(clamp(ANALOG_CENTER + yaw * ANALOG_GAIN, 0f, ANALOG_MAX));
        // Invert pitch so tilting the tip upward initially moves the stick upward.
        analogY = Math.round(clamp(ANALOG_CENTER - pitch * ANALOG_GAIN, 0f, ANALOG_MAX));
    }

    private synchronized void updateOrientation(float dt) {
        // Linux MotionPlus mapping: RX=yaw, RY=roll, RZ=pitch.
        float rawWx = (ry - biasRy) / GYRO_UNITS_PER_DPS;
        float rawWy = (rz - biasRz) / GYRO_UNITS_PER_DPS;
        float rawWz = (rx - biasRx) / GYRO_UNITS_PER_DPS;

        float alpha = dt / (GYRO_FILTER_TAU + dt);
        filteredWx += (rawWx - filteredWx) * alpha;
        filteredWy += (rawWy - filteredWy) * alpha;
        filteredWz += (rawWz - filteredWz) * alpha;

        float wx = deadZone(filteredWx) * DEG_TO_RAD;
        float wy = deadZone(filteredWy) * DEG_TO_RAD;
        float wz = deadZone(filteredWz) * DEG_TO_RAD;
        integrateGyro(wx, wy, wz, dt);
        correctTiltFromAccelerometer(dt);
    }

    private static float deadZone(float v) { return Math.abs(v) < DEAD_ZONE_DPS ? 0f : v; }

    private void integrateGyro(float wx, float wy, float wz, float dt) {
        float speed = (float) Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (speed < 1.0e-7f) return;
        float halfAngle = speed * dt * 0.5f;
        float s = (float) Math.sin(halfAngle) / speed;
        float dw = (float) Math.cos(halfAngle);
        float dx = wx * s, dy = wy * s, dz = wz * s;

        // Body/local angular velocity: q = q * deltaQ.
        float nw = qW * dw - qX * dx - qY * dy - qZ * dz;
        float nx = qW * dx + qX * dw + qY * dz - qZ * dy;
        float ny = qW * dy - qX * dz + qY * dw + qZ * dx;
        float nz = qW * dz + qX * dy - qY * dx + qZ * dw;
        setNormalizedQuaternion(nw, nx, ny, nz);
    }

    private void correctTiltFromAccelerometer(float dt) {
        if (!gravityCalibrated || lastAccelNs == 0L) return;
        long age = SystemClock.elapsedRealtimeNanos() - lastAccelNs;
        if (age > 250_000_000L) return; // ignore stale accelerometer data

        float[] a = new float[3];
        getMappedAcceleration(a);
        float mag = (float) Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        if (mag < gravityMagnitude * ACCEL_MIN_RATIO || mag > gravityMagnitude * ACCEL_MAX_RATIO) return;

        float mx = a[0] / mag, my = a[1] / mag, mz = a[2] / mag;

        // Predicted gravity in the controller/body frame: inverse(q) * gravityWorld * q.
        float px = inverseRotateX(gravityWorldX, gravityWorldY, gravityWorldZ);
        float py = inverseRotateY(gravityWorldX, gravityWorldY, gravityWorldZ);
        float pz = inverseRotateZ(gravityWorldX, gravityWorldY, gravityWorldZ);

        // Cross(measured, predicted) gives the small correction rotation.
        float cx = my * pz - mz * py;
        float cy = mz * px - mx * pz;
        float cz = mx * py - my * px;
        float crossMag = (float) Math.sqrt(cx * cx + cy * cy + cz * cz);
        float dot = clamp(mx * px + my * py + mz * pz, -1f, 1f);
        if (crossMag < 1.0e-5f) return;
        float errorAngle = (float) Math.atan2(crossMag, dot);
        float correctionAngle = Math.min(errorAngle * ACCEL_CORRECTION_GAIN * dt, 0.035f);
        float scale = correctionAngle / crossMag;
        applyLocalCorrection(cx * scale, cy * scale, cz * scale);
    }

    // Inverse rotation by q, applied to the calibrated world gravity vector.
    private float inverseRotateX(float vx, float vy, float vz) {
        float tx = 2f * (-qY * vz + qZ * vy);
        float ty = 2f * (-qZ * vx + qX * vz);
        float tz = 2f * (-qX * vy + qY * vx);
        return vx + qW * tx + (-qY * tz + qZ * ty);
    }
    private float inverseRotateY(float vx, float vy, float vz) {
        float tx = 2f * (-qY * vz + qZ * vy);
        float ty = 2f * (-qZ * vx + qX * vz);
        float tz = 2f * (-qX * vy + qY * vx);
        return vy + qW * ty + (-qZ * tx + qX * tz);
    }
    private float inverseRotateZ(float vx, float vy, float vz) {
        float tx = 2f * (-qY * vz + qZ * vy);
        float ty = 2f * (-qZ * vx + qX * vz);
        float tz = 2f * (-qX * vy + qY * vx);
        return vz + qW * tz + (-qX * ty + qY * tx);
    }

    private void applyLocalCorrection(float x, float y, float z) {
        float angle = (float) Math.sqrt(x * x + y * y + z * z);
        if (angle < 1.0e-7f) return;
        float half = angle * 0.5f;
        float s = (float) Math.sin(half) / angle;
        float dw = (float) Math.cos(half);
        float dx = x * s, dy = y * s, dz = z * s;
        float nw = qW * dw - qX * dx - qY * dy - qZ * dz;
        float nx = qW * dx + qX * dw + qY * dz - qZ * dy;
        float ny = qW * dy - qX * dz + qY * dw + qZ * dx;
        float nz = qW * dz + qX * dy - qY * dx + qZ * dw;
        setNormalizedQuaternion(nw, nx, ny, nz);
    }

    private void setNormalizedQuaternion(float w, float x, float y, float z) {
        float n = (float) Math.sqrt(w * w + x * x + y * y + z * z);
        if (!Float.isFinite(n) || n < 1.0e-6f) return;
        qW = w / n; qX = x / n; qY = y / n; qZ = z / n;
    }

    private static float clamp(float v, float lo, float hi) { return Math.max(lo, Math.min(hi, v)); }

    private void writePacket(ByteBuffer packet, InetAddress destination, DatagramSocket socket)
            throws Exception {
        packet.clear();
        packet.putInt(MAGIC_KBQ1);
        packet.putShort((short) (sequence++ & 0xFFFF));
        packet.putShort((short) 0);
        packet.putShort((short) analogX);
        packet.putShort((short) analogY);
        // Keep orientation fixed: this test sends movement only through the analog axes.
        packet.putFloat(1f); packet.putFloat(0f); packet.putFloat(0f); packet.putFloat(0f);
        while (packet.position() < 45) packet.put((byte) 0);
        packet.put((byte) 0); // right hand
        socket.send(new DatagramPacket(packet.array(), PACKET_SIZE, destination, TARGET_PORT));
    }

    @Override
    public synchronized void stopReading() {
        running = false;
        destroyProcess(motionProcess);
        destroyProcess(accelProcess);
        if (discoveryThread != null) discoveryThread.interrupt();
        if (motionThread != null) motionThread.interrupt();
        if (accelThread != null) accelThread.interrupt();
        if (orientationThread != null) orientationThread.interrupt();
        motionProcess = null;
        accelProcess = null;
        status = "Parado";
    }

    private static void destroyProcess(Process p) {
        if (p == null) return;
        try { p.destroy(); p.getInputStream().close(); } catch (Exception ignored) { }
    }

    @Override
    public synchronized String getLatest() {
        return String.format(Locale.US,
                "MOTIONPLUS\nRX: %d\nRY: %d\nRZ: %d\n\n" +
                "ACELERÔMETRO\nAX: %d\nAY: %d\nAZ: %d\n\n" +
                "ORIENTAÇÃO 3D\nQW: %.5f\nQX: %.5f\nQY: %.5f\nQZ: %.5f\n\n%s",
                rx, ry, rz, ax, ay, az, qW, qX, qY, qZ, status);
    }

    @Override public void destroy() { stopReading(); }
    @Override public void exit() { stopReading(); }
}