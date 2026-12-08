package br.com.miguel.wiimotionbridge;

import android.app.Activity;
import android.content.ComponentName;
import android.content.ServiceConnection;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.IBinder;
import android.graphics.Typeface;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import rikka.shizuku.Shizuku;

public class MainActivity extends Activity {
    private static final int REQUEST_CODE = 731;
    private TextView status;
    private TextView values;
    private ISensorService sensorService;
    private boolean bound = false;
    private final Handler handler = new Handler();
    private final Runnable refresh = new Runnable() {
        @Override public void run() {
            if (sensorService != null) {
                try { values.setText(sensorService.getLatest()); }
                catch (Exception e) { setStatus("Falha ao consultar o serviço: " + e.getMessage()); }
            }
            handler.postDelayed(this, 250);
        }
    };

    private final Shizuku.OnRequestPermissionResultListener permissionListener = (requestCode, grantResult) -> {
        if (requestCode == REQUEST_CODE) {
            if (grantResult == PackageManager.PERMISSION_GRANTED) bindSensorService();
            else setStatus("Permissão Shizuku negada.");
        }
    };

    private final ServiceConnection serviceConnection = new ServiceConnection() {
        @Override public void onServiceConnected(ComponentName name, IBinder service) {
            sensorService = ISensorService.Stub.asInterface(service);
            bound = true;
            setStatus("Serviço conectado pelo Shizuku. UID esperado: shell (2000).");
            handler.removeCallbacks(refresh);
            handler.post(refresh);
        }
        @Override public void onServiceDisconnected(ComponentName name) {
            sensorService = null;
            bound = false;
            setStatus("Serviço Shizuku desconectado.");
        }
    };

    @Override public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Shizuku.addRequestPermissionResultListener(permissionListener);
        buildUi();
        updateShizukuStatus();
    }

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(28, 36, 28, 28);
        root.setBackgroundColor(0xFFF4F7FA);

        TextView title = new TextView(this);
        title.setText("WiiMotion Bridge");
        title.setTextSize(26);
        title.setTypeface(null, Typeface.BOLD);
        title.setTextColor(0xFF102A43);
        root.addView(title);

        TextView intro = new TextView(this);
        intro.setText("Etapa 1 — teste de leitura do giroscópio MotionPlus.\nConecte o Wii Remote antes de iniciar.");
        intro.setTextSize(15);
        intro.setTextColor(0xFF334E68);
        intro.setPadding(0, 12, 0, 20);
        root.addView(intro);

        Button permission = new Button(this);
        permission.setText("Autorizar / conectar Shizuku");
        permission.setOnClickListener(v -> requestShizukuPermission());
        root.addView(permission);

        Button start = new Button(this);
        start.setText("Iniciar leitura dos sensores");
        start.setOnClickListener(v -> startReading());
        root.addView(start);

        Button stop = new Button(this);
        stop.setText("Parar leitura");
        stop.setOnClickListener(v -> stopReading());
        root.addView(stop);

        status = new TextView(this);
        status.setTextSize(14);
        status.setTextColor(0xFF486581);
        status.setPadding(0, 18, 0, 18);
        root.addView(status);

        values = new TextView(this);
        values.setText("RX: —\nRY: —\nRZ: —");
        values.setTextSize(22);
        values.setTypeface(Typeface.MONOSPACE, Typeface.BOLD);
        values.setTextColor(0xFF102A43);
        values.setPadding(0, 20, 0, 20);
        root.addView(values);

        TextView note = new TextView(this);
        note.setText("Teste bruto dos três eixos do MotionPlus. Esta versão ainda não calcula orientação 3D nem envia dados ao StormVR.");
        note.setTextSize(13);
        note.setTextColor(0xFF627D98);
        root.addView(note);

        ScrollView scroll = new ScrollView(this);
        scroll.addView(root);
        setContentView(scroll);
    }

    private void updateShizukuStatus() {
        if (!Shizuku.pingBinder()) setStatus("Shizuku não está ativo. Inicie-o e volte aqui.");
        else if (Shizuku.checkSelfPermission() == PackageManager.PERMISSION_GRANTED) setStatus("Shizuku ativo e autorizado.");
        else setStatus("Shizuku ativo, mas falta autorizar este aplicativo.");
    }

    private void requestShizukuPermission() {
        if (!Shizuku.pingBinder()) {
            setStatus("Shizuku não está ativo. Inicie-o primeiro.");
            return;
        }
        if (Shizuku.checkSelfPermission() == PackageManager.PERMISSION_GRANTED) bindSensorService();
        else Shizuku.requestPermission(REQUEST_CODE);
    }

    private void bindSensorService() {
        if (bound) { setStatus("Serviço já conectado."); return; }
        Shizuku.UserServiceArgs args = new Shizuku.UserServiceArgs(
                new ComponentName(getPackageName(), SensorUserService.class.getName()))
                .daemon(false).processNameSuffix("sensor").tag("WiiMotionBridgeSensor").version(2);
        Shizuku.bindUserService(args, serviceConnection);
        setStatus("Solicitando serviço com identidade shell...");
    }

    private void startReading() {
        if (sensorService == null) {
            if (Shizuku.pingBinder() && Shizuku.checkSelfPermission() == PackageManager.PERMISSION_GRANTED) bindSensorService();
            else requestShizukuPermission();
            setStatus("Conectando ao serviço. Toque em Iniciar novamente quando conectar.");
            return;
        }
        try { sensorService.startReading(); setStatus("Lendo /dev/input/event15. Mova o Wii Remote."); }
        catch (Exception e) { setStatus("Não foi possível iniciar a leitura: " + e.getMessage()); }
    }

    private void stopReading() {
        if (sensorService != null) {
            try { sensorService.stopReading(); } catch (Exception ignored) { }
        }
        setStatus("Leitura parada.");
    }

    private void setStatus(String text) { if (status != null) status.setText(text); }

    @Override protected void onDestroy() {
        handler.removeCallbacks(refresh);
        stopReading();
        if (bound) {
            Shizuku.UserServiceArgs args = new Shizuku.UserServiceArgs(
                    new ComponentName(getPackageName(), SensorUserService.class.getName()))
                    .daemon(false).processNameSuffix("sensor").tag("WiiMotionBridgeSensor").version(2);
            Shizuku.unbindUserService(args, serviceConnection, true);
        }
        Shizuku.removeRequestPermissionResultListener(permissionListener);
        super.onDestroy();
    }
}
