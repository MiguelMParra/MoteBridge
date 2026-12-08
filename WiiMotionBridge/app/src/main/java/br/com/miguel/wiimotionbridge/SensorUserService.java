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
 * Wii Remote accelerometer -> virtual right analog stick for StormVR.
 * This test version does not use the MotionPlus gyroscope.
 */
public class SensorUserService extends ISensorService.Stub {
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int MAGIC_KBQ1 = 0x3151424B;
    private static final int PACKET_SIZE = 46;

    private static final long CALIBRATION_MS = 3000L;
    private static final long SEND_INTERVAL_MS = 10L;

    // Accelerometer tuning. Smaller range = more sensitive stick movement.
    private static final float ACCEL_DEAD_ZONE_G = 0.045f;
    private static final float ACCEL_FULL_SCALE_G = 0.35f;
    private static final float ACCEL_FILTER_TAU = 0.080f;

    private static final int ANALOG_CENTER = 2048;
    private static final int ANALOG_MAX = 4095;

    private static final Pattern EVENT_PATH = Pattern.compile("(/dev/input/event\\d+)");
    private static final Pattern NAME_LINE = Pattern.compile("name:\\s*\"([^\"]+)\"");
    private static final Pattern ACCEL_EVENT = Pattern.compile(
            "EV_ABS\\s+ABS_(AX|AY|AZ|X|Y|Z)\\s+([0-9a-fA-F]+)");

    private volatile boolean running;
    private volatile Process accelProcess;
    private Thread discoveryThread;
    private Thread accelThread;
    private Thread sendThread;

    private volatile String accelDevice = "";
    private volatile String status = "Aguardando acelerometro do Wii Remote";

    private volatile int ax, ay, az;
    private volatile long lastAccelNs;

    private double sumAx, sumAy, sumAz;
    private int countAx, countAy, countAz;
    private float baseAx, baseAy, baseAz;
    private float gravityMagnitude;
    private volatile boolean calibrated;
    private long calibrationStartNs;

    private float filteredX, filteredY;
    private volatile int analogX = ANALOG_CENTER;
    private volatile int analogY = ANALOG_CENTER;
    private volatile int sequence;

    public SensorUserService() { super(); }

    @Override
    public synchronized void startReading() {
        if (running) return;
        running = true;
        accelDevice = "";
        ax = ay = az = 0;
        lastAccelNs = 0L;
        sumAx = sumAy = sumAz = 0.0;
        countAx = countAy = countAz = 0;
        baseAx = baseAy = baseAz = 0f;
        gravityMagnitude = 0f;
        calibrated = false;
        filteredX = filteredY = 0f;
        analogX = analogY = ANALOG_CENTER;
        sequence = 0;
        calibrationStartNs = SystemClock.elapsedRealtimeNanos();
        status = "TESTE ANALOGICO: procurando acelerometro do Wii Remote";

        discoveryThread = new Thread(this::discoverAndStartReader, "WiiAccel-Discovery");
        discoveryThread.start();
        sendThread = new Thread(this::sendAnalog, "WiiAccel-UDP");
        sendThread.start();
    }

    private static final class InputDevice {
        final String path;
        final String name;
        InputDevice(String path, String name) {
            this.path = path;
            this.name = name;
        }
    }

    private List<InputDevice> listInputDevices() throws Exception {
        List<InputDevice> devices = new ArrayList<>();
        Process p = new ProcessBuilder("/system/bin/getevent", "-lp")
                .redirectErrorStream(true).start();
        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(p.getInputStream()))) {
            String currentPath = null;
            String line;
            while (running && (line = reader.readLine()) != null) {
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

    private void discoverAndStartReader() {
        try {
            List<InputDevice> devices = listInputDevices();
            InputDevice bestAccel = null;
            InputDevice onlyAccel = null;
            int bestScore = 0;
            int accelCount = 0;

            for (InputDevice device : devices) {
                String name = device.name.toLowerCase(Locale.ROOT);
                if (!name.contains("accelerometer")) continue;

                onlyAccel = device;
                accelCount++;
                int score = (name.contains("wii") || name.contains("nintendo")) ? 2
                        : (name.contains("remote") ? 1 : 0);
                if (score > bestScore) {
                    bestAccel = device;
                    bestScore = score;
                }
            }

            if (bestAccel != null) {
                accelDevice = bestAccel.path;
            } else if (accelCount == 1 && onlyAccel != null) {
                // Use a generic accelerometer only when it is the sole candidate.
                accelDevice = onlyAccel.path;
            }

            if (accelDevice.isEmpty()) {
                status = "Acelerometro do Wii Remote nao identificado";
                return;
            }

            synchronized (this) {
                calibrationStartNs = SystemClock.elapsedRealtimeNanos();
                sumAx = sumAy = sumAz = 0.0;
                countAx = countAy = countAz = 0;
                calibrated = false;
            }

            status = "Acelerometro encontrado; mantenha o controle parado por 3 segundos";
            accelThread = new Thread(() -> readAccelerometer(accelDevice),
                    "WiiMotion-Accelerometer");
            accelThread.start();
        } catch (Exception e) {
            if (running) status = "Erro ao procurar acelerometro: " + e.getMessage();
        }
    }

    private void readAccelerometer(String device) {
        Process process = null;
        try {
            process = new ProcessBuilder("/system/bin/getevent", "-lt", device)
                    .redirectErrorStream(true).start();
            accelProcess = process;
            try (BufferedReader reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream()))) {
                String line;
                while (running && (line = reader.readLine()) != null) {
                    Matcher matcher = ACCEL_EVENT.matcher(line);
                    if (!matcher.find()) continue;

                    int value = parseHex(matcher.group(2));
                    synchronized (this) {
                        switch (matcher.group(1)) {
                            case "X":
                            case "AX":
                                ax = value;
                                if (!calibrated) {
                                    sumAx += value;
                                    countAx++;
                                }
                                break;
                            case "Y":
                            case "AY":
                                ay = value;
                                if (!calibrated) {
                                    sumAy += value;
                                    countAy++;
                                }
                                break;
                            case "Z":
                            case "AZ":
                                az = value;
                                if (!calibrated) {
                                    sumAz += value;
                                    countAz++;
                                }
                                break;
                        }
                        lastAccelNs = SystemClock.elapsedRealtimeNanos();
                        finishCalibrationIfReady();
                        if (calibrated) updateAnalogFromAcceleration();
                    }
                }
            }
            if (running) status = "Leitura do acelerometro encerrada";
        } catch (Exception e) {
            if (running) status = "Erro no acelerometro: " + e.getMessage();
        } finally {
            if (process != null) process.destroy();
            if (accelProcess == process) accelProcess = null;
        }
    }

    private static int parseHex(String value) {
        return (int) Long.parseLong(value, 16);
    }

    private synchronized void finishCalibrationIfReady() {
        if (calibrated) return;
        long elapsedMs = (SystemClock.elapsedRealtimeNanos() - calibrationStartNs)
                / 1_000_000L;
        if (elapsedMs < CALIBRATION_MS) return;

        if (countAx < 5 || countAy < 5 || countAz < 5) {
            status = "Calibracao incompleta: aguardando AX/AY/AZ";
            return;
        }

        baseAx = (float) (sumAx / countAx);
        baseAy = (float) (sumAy / countAy);
        baseAz = (float) (sumAz / countAz);
        gravityMagnitude = (float) Math.sqrt(
                baseAx * baseAx + baseAy * baseAy + baseAz * baseAz);

        if (!Float.isFinite(gravityMagnitude) || gravityMagnitude < 1f) {
            status = "Falha na calibracao do acelerometro";
            return;
        }

        calibrated = true;
        status = "TESTE ANALOGICO por acelerometro ativo; incline o controle para mirar";
    }

    /**
     * Convert changes in the gravity vector into stick position.
     * X uses the Wii Remote's lateral axis; Y uses its forward/back axis.
     * The baseline is the controller's position during the 3-second calibration.
     */
    private synchronized void updateAnalogFromAcceleration() {
        float gX = (ax - baseAx) / gravityMagnitude;
        float gY = (ay - baseAy) / gravityMagnitude;

        // The earlier physical tests found AX for left/right and AY for tip up/down.
        // Signs are chosen so the stick moves in the corresponding direction.
        float targetX = -gX;
        float targetY = -gY;

        float dt = SEND_INTERVAL_MS / 1000f;
        float alpha = dt / (ACCEL_FILTER_TAU + dt);
        filteredX += (targetX - filteredX) * alpha;
        filteredY += (targetY - filteredY) * alpha;

        float x = applyDeadZone(filteredX);
        float y = applyDeadZone(filteredY);

        float normalizedX = clamp(x / ACCEL_FULL_SCALE_G, -1f, 1f);
        float normalizedY = clamp(y / ACCEL_FULL_SCALE_G, -1f, 1f);

        analogX = Math.round(ANALOG_CENTER + normalizedX * ANALOG_CENTER);
        analogY = Math.round(ANALOG_CENTER + normalizedY * ANALOG_CENTER);
    }

    private static float applyDeadZone(float value) {
        float magnitude = Math.abs(value);
        if (magnitude <= ACCEL_DEAD_ZONE_G) return 0f;
        return Math.copySign(magnitude - ACCEL_DEAD_ZONE_G, value);
    }

    private void sendAnalog() {
        try (DatagramSocket socket = new DatagramSocket()) {
            InetAddress destination = InetAddress.getByName(TARGET_IP);
            ByteBuffer packet = ByteBuffer.allocate(PACKET_SIZE)
                    .order(ByteOrder.LITTLE_ENDIAN);

            while (running) {
                if (calibrated) {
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

    private void writePacket(ByteBuffer packet, InetAddress destination,
                             DatagramSocket socket) throws Exception {
        packet.clear();
        packet.putInt(MAGIC_KBQ1);
        packet.putShort((short) (sequence++ & 0xFFFF));
        packet.putShort((short) 0);
        packet.putShort((short) analogX);
        packet.putShort((short) analogY);
        // Keep orientation fixed: this test sends movement only through analog axes.
        packet.putFloat(1f);
        packet.putFloat(0f);
        packet.putFloat(0f);
        packet.putFloat(0f);
        while (packet.position() < 45) packet.put((byte) 0);
        packet.put((byte) 0); // right hand
        socket.send(new DatagramPacket(packet.array(), PACKET_SIZE,
                destination, TARGET_PORT));
    }

    private static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }

    @Override
    public synchronized void stopReading() {
        running = false;
        destroyProcess(accelProcess);
        if (discoveryThread != null) discoveryThread.interrupt();
        if (accelThread != null) accelThread.interrupt();
        if (sendThread != null) sendThread.interrupt();
        accelProcess = null;
        status = "Parado";
    }

    private static void destroyProcess(Process process) {
        if (process == null) return;
        try {
            process.destroy();
            process.getInputStream().close();
        } catch (Exception ignored) {
        }
    }

    @Override
    public synchronized String getLatest() {
        return String.format(Locale.US,
                "ACELERÔMETRO (CONTROLE ANALÓGICO)\n" +
                "AX: %d\nAY: %d\nAZ: %d\n\n" +
                "BASE DE CALIBRAÇÃO\n" +
                "AX: %.1f\nAY: %.1f\nAZ: %.1f\n\n" +
                "ANALÓGICO\nX: %d\nY: %d\n\n%s",
                ax, ay, az, baseAx, baseAy, baseAz,
                analogX, analogY, status);
    }

    @Override public void destroy() { stopReading(); }
    @Override public void exit() { stopReading(); }
}
