// ESP32: lee el control 433 MHz (RX470 + rc-switch), manda A/B/C/D a la Raspberry por UART,
// recibe números de audio desde la Raspberry (ej. "1\n", "15\n") y reproduce /1.mp3, /15.mp3
// por el amplificador I2S NS4168 desde LittleFS.

#include <RCSwitch.h>
#include <LittleFS.h>
#include <AudioFileSourceLittleFS.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutputI2S.h>
#include <math.h>

// ---- Pines ----
const int PIN_RX   = 32;      // DO del RX470 (con divisor 10k/20k)
const int PIN_TX2  = 17;      // TX2 -> GPIO 15 (RX) de la Raspberry Pi
const int PIN_RX2  = 16;      // RX2 <- GPIO 14 (TX) de la Raspberry Pi
const int PIN_EN   = 4;       // EN_ESP32 (habilitación para el 74LS08)
const int PIN_BCLK = 26;      // I2S BCLK  -> NS4168
const int PIN_LRC  = 25;      // I2S LRCLK -> NS4168
const int PIN_DIN  = 22;      // I2S DIN   -> NS4168

// ---- Códigos del control 433 MHz ----
const unsigned long DIRECCION = 0x33DAC0;
const unsigned long MASCARA   = 0xFFFFF0;
const unsigned long COD_A = 0x33DAC1;
const unsigned long COD_B = 0x33DAC2;
const unsigned long COD_C = 0x33DAC4;
const unsigned long COD_D = 0x33DAC8;

RCSwitch mySwitch = RCSwitch();
AudioOutputI2S *out = nullptr;
AudioGeneratorMP3 *mp3 = nullptr;
AudioFileSourceLittleFS *file = nullptr;

String bufferSerial = "";

// Detiene cualquier MP3 en reproducción y libera el archivo
void detenerAudio() {
  if (mp3 != nullptr && mp3->isRunning()) {
    mp3->stop();
  }
  if (file != nullptr) {
    delete file;
    file = nullptr;
  }
}

// Busca "/<numero>.mp3" en LittleFS y comienza a reproducirlo sin bloquear el loop
void reproducirClip(int numero) {
  detenerAudio();

  char ruta[24];
  snprintf(ruta, sizeof(ruta), "/%d.mp3", numero);

  if (!LittleFS.exists(ruta)) {
    Serial.print("Audio no encontrado en flash: ");
    Serial.println(ruta);
    return;
  }

  file = new AudioFileSourceLittleFS(ruta);
  if (mp3->begin(file, out)) {
    Serial.print("Reproduciendo: ");
    Serial.println(ruta);
  } else {
    Serial.print("Error al decodificar: ");
    Serial.println(ruta);
    delete file;
    file = nullptr;
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, PIN_RX2, PIN_TX2);

  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);

  mySwitch.enableReceive(PIN_RX);

  if (!LittleFS.begin(true)) {
    Serial.println("Error al montar LittleFS");
  }

  out = new AudioOutputI2S();
  out->SetPinout(PIN_BCLK, PIN_LRC, PIN_DIN);
  out->SetGain(1.5f);  // Ajustar entre 0.1 y 1.0 según volumen deseado

  mp3 = new AudioGeneratorMP3();

  Serial.println("ESP32 listo: control 433 MHz + reproducción MP3 por UART");
}

void loop() {
  // 1. Mantener reproducción MP3 activa (no bloqueante)
  if (mp3->isRunning()) {
    if (!mp3->loop()) {
      detenerAudio();
    }
  }

  // 2. Leer control remoto 433 MHz y enviar A/B/C/D a la Raspberry Pi
  if (mySwitch.available()) {
    unsigned long v = mySwitch.getReceivedValue();
    mySwitch.resetAvailable();

    if (mySwitch.getReceivedBitlength() == 24 && (v & MASCARA) == DIRECCION) {
      char letra = 0;
      float tono = 0;
      if (v == COD_A)      { letra = 'A'; tono = 880; }
      else if (v == COD_B) { letra = 'B'; tono = 660; }
      else if (v == COD_C) { letra = 'C'; tono = 520; }
      else if (v == COD_D) { letra = 'D'; tono = 330; }

      static uint32_t ultimo = 0;
      if (letra && millis() - ultimo >= 1000) {
        ultimo = millis();
        Serial2.write(letra);
        Serial.print("Enviado a Raspi: ");
        Serial.println(letra);
      }
    }
  }

  // 3. Leer comandos de audio desde la Raspberry Pi (ej. "1\n", "12\n")
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') {
      if (bufferSerial.length() > 0) {
        int numClip = bufferSerial.toInt();
        bufferSerial = "";
        if (numClip > 0) {
          reproducirClip(numClip);
        } else {
          detenerAudio();  // Enviar "0\n" silencia el audio actual
        }
      }
    } else if (isDigit(c) && bufferSerial.length() < 6) {
      bufferSerial += c;
    }
  }
}