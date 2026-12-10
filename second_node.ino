// ============================================================
//  Slope monitor - LoRa TRANSMITTER (the board with the sensors)
//  Sends raw soil + tilt readings over LoRa every 5 s.
//  The gateway board (gateway_lora.ino) receives them and passes them
//  to app.py over USB. Board: ESP32 Dev Module. Library: "LoRa" (Sandeep Mistry).
//  Only use this once the Ra-02 test prints "version 0x12 ... OK".
// ============================================================
#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>

#define NODE_ID 2                        // the remote node is Node 2 (the gateway board is Node 1)
const uint32_t SEND_MS = 5000;

const int PIN_SOIL = 34;
const int PIN_SDA = 21, PIN_SCL = 22; 
const int PIN_LORA_NSS = 5, PIN_LORA_RST = 14, PIN_LORA_DIO0 = 26;

const uint8_t MAGIC = 0xB4;
struct __attribute__((packed)) RawPacket {
  uint8_t  magic;
  uint8_t  id;
  uint16_t seq;
  uint16_t soil;      // raw ADC reading 0-4095
  float    tilt;      // degrees from the start-up position
  uint8_t  mpu;       // 1 = tilt sensor found
};

const int MPU = 0x68;
bool mpuOk = false, loraOk = false;
float bx = 0, by = 0, bz = 0;
uint16_t seqNo = 0;

bool readAccel(float &x, float &y, float &z) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, 6) != 6) return false;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  x = ax / 16384.0; y = ay / 16384.0; z = az / 16384.0;
  return true;
}

float readTiltDeg() {
  float x, y, z;
  if (!mpuOk || !readAccel(x, y, z)) return 0;
  float dot = x * bx + y * by + z * bz;
  float m1 = sqrt(x * x + y * y + z * z);
  float m2 = sqrt(bx * bx + by * by + bz * bz);
  if (m1 < 0.01 || m2 < 0.01) return 0;
  float c = dot / (m1 * m2);
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acos(c) * 57.2958;
}

float readSoilRaw() {
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += analogRead(PIN_SOIL); delay(5); }
  return sum / 20.0;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("LoRa transmitter boot");

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);
  mpuOk = (Wire.endTransmission() == 0);
  if (mpuOk) {                       // keep the board still for 2 s after reset
    delay(500);
    for (int i = 0; i < 20; i++) {
      float x, y, z;
      if (readAccel(x, y, z)) { bx += x; by += y; bz += z; }
      delay(20);
    }
    bx /= 20; by /= 20; bz /= 20;
  }
  Serial.println(mpuOk ? "MPU-6050: OK" : "MPU-6050: FAILED (tilt will read 0)");

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraOk = LoRa.begin(433E6);
  if (loraOk) LoRa.setTxPower(10);   // low power for bench tests
  Serial.println(loraOk ? "LoRa: OK" : "LoRa: FAILED (check wiring)");
}

void loop() {
  float soil = readSoilRaw();
  float tilt = readTiltDeg();
  RawPacket p = { MAGIC, NODE_ID, seqNo++, (uint16_t)soil, tilt, (uint8_t)(mpuOk ? 1 : 0) };

  if (loraOk) {
    LoRa.beginPacket();
    LoRa.write((uint8_t*)&p, sizeof(p));
    LoRa.endPacket();
  }
  Serial.printf("seq %u | soil %.0f | tilt %.1f deg | %s\n",
                p.seq, soil, tilt, loraOk ? "sent" : "NOT sent (LoRa failed)");
  delay(SEND_MS - 100);
}