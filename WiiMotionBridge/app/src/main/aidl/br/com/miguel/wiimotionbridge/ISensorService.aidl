package br.com.miguel.wiimotionbridge;

interface ISensorService {
    void startReading();
    void stopReading();
    String getLatest();
    void destroy();
    void exit();
}
