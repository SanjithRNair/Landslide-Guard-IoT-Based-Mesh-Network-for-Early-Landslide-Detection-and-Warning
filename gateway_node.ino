// ============================================================
//  Slope monitor - GATEWAY BOARD (Node 1 + LoRa receiver + USB to the laptop)
//  - measures its own soil moisture + tilt (this is Node 1)
//  - receives readings from the remote board (lora_tx.ino, Node 2) over LoRa
//  - prints one JSON line per reading to USB, which app.py reads:
//       {"id":1,"soil":2843,"tilt":3.20,"mpu":1}
//       {"id":2,"soil":3010,"tilt":0.80,"mpu":1,"rssi":-61,"seq":17}
//  - sounds the buzzer when app.py sends BUZZ:1 (see the buzzer wiring notes)
//  Board: ESP32 Dev Module. Library: "LoRa" (Sandeep Mistry).
//  Wiring: soil G34, MPU-6050 SDA G21 / SCL G22, Ra-02 on G5/G14/G26/G18/G19/G23,
//          buzzer on G25 through a transistor.
//  If LoRa fails, Node 1's own readings still go to the laptop.
//  Close Serial Monitor before running app.py.
//
//  CHANGES in this version:
//   - readAccel(): fixed byte-order bug (the cause of tilt always reading 0)
//   - optional LoRa CRC + sync word (set USE_CRC_SYNC to 0 until lora_tx.ino
//     has the same two lines, otherwise no packets will be received)
//   - ignores remote packets that claim to be Node 1
//   - boot prints the tilt baseline so you can see the MPU is really working
// ============================================================
#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>

#define NODE_ID 1
#define USE_CRC_SYNC 1          // 1 = CRC + sync word (add the same to lora_tx.ino), 0 = off
const uint8_t LORA_SYNC_WORD = 0x5A;   // must be identical on both boards

const uint32_t SEND_MS = 1000;
const uint32_t BUZZ_TIMEOUT_MS = 6000;   // failsafe: off if app.py stops talking

const int PIN_SOIL = 34;
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_BUZZER = 25;
const int PIN_LORA_NSS = 5, PIN_LORA_RST = 14, PIN_LORA_DIO0 = 26;

const uint8_t MAGIC = 0xB4;
struct __attribute__((packed)) RawPacket {   // must match lora_tx.ino
  uint8_t  magic;
  uint8_t  id;
  uint16_t seq;
  uint16_t soil;
  float    tilt;
  uint8_t  mpu;
};

const int MPU = 0x68;
bool mpuOk = false, loraOk = false;
float bx = 0, by = 0, bz = 0;
bool buzzOn = false;
uint32_t lastCmd = 0;
String cmdBuf;

// packet handed over from the LoRa interrupt to the main loop
volatile bool rxFlag = false;
uint8_t rxBuf[sizeof(RawPacket)];
volatile int rxRssi = 0;

void onLoRaReceive(int size) {
  if (size != (int)sizeof(RawPacket) || rxFlag) {
    while (LoRa.available()) LoRa.read();    // wrong size, or the last one is not handled yet
    return;
  }
  for (int i = 0; i < size; i++) rxBuf[i] = LoRa.read();
  rxRssi = LoRa.packetRssi();
  rxFlag = true;
}

void printRemote() {
  if (!rxFlag) return;
  RawPacket p;
  memcpy(&p, rxBuf, sizeof(p));
  int rssi = rxRssi;
  rxFlag = false;
  if (p.magic != MAGIC) return;
  if (p.id == NODE_ID) return;               // would be mixed up with this board's own data
  Serial.printf("{\"id\":%u,\"soil\":%u,\"tilt\":%.2f,\"mpu\":%u,\"rssi\":%d,\"seq\":%u}\n",
                p.id, p.soil, p.tilt, p.mpu, rssi, p.seq);
}

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      cmdBuf.trim();
      if (cmdBuf == "BUZZ:1") { buzzOn = true; lastCmd = millis(); }
      else if (cmdBuf == "BUZZ:0") { buzzOn = false; }
      cmdBuf = "";
    } else if (cmdBuf.length() < 20) {
      cmdBuf += c;
    }
  }
}

void driveBuzzer() {
  if (buzzOn && millis() - lastCmd > BUZZ_TIMEOUT_MS) buzzOn = false;
  digitalWrite(PIN_BUZZER, buzzOn ? ((millis() / 400) % 2) : LOW);   // beep-beep
}

// FIXED: the high byte is now always read before the low byte.
// The old "(Wire.read() << 8) | Wire.read()" has no guaranteed evaluation order,
// and on the ESP32 it swapped the bytes, so every axis came out near 0
// and readTiltDeg() returned 0 all the time.
bool readAccel(float &x, float &y, float &z) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 6) != 6) return false;
  int16_t ax = Wire.read() << 8; ax |= Wire.read();
  int16_t ay = Wire.read() << 8; ay |= Wire.read();
  int16_t az = Wire.read() << 8; az |= Wire.read();
  x = ax / 16384.0;
  y = ay / 16384.0;
  z = az / 16384.0;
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
  Serial.println("Gateway boot (lines starting with { are data)");

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);          // wake the MPU-6050
  mpuOk = (Wire.endTransmission() == 0);
  if (mpuOk) {                              // keep the board still for ~1 s after reset
    delay(500);
    int n = 0;
    for (int i = 0; i < 20; i++) {
      float x, y, z;
      if (readAccel(x, y, z)) { bx += x; by += y; bz += z; n++; }
      delay(20);
    }
    if (n > 0) { bx /= n; by /= n; bz /= n; }
    else mpuOk = false;
  }
  Serial.println(mpuOk ? "MPU-6050: OK" : "MPU-6050: FAILED (tilt will read 0)");
  if (mpuOk) {
    // At rest the three numbers should have a combined length of about 1.00 (gravity)
    Serial.printf("Tilt baseline x=%.3f y=%.3f z=%.3f (length should be ~1.0)\n", bx, by, bz);
  }

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraOk = LoRa.begin(433E6);
  if (loraOk) {
#if USE_CRC_SYNC
    LoRa.setSyncWord(LORA_SYNC_WORD);   // lora_tx.ino needs the same line
    LoRa.enableCrc();                   // lora_tx.ino needs the same line
#endif
    LoRa.onReceive(onLoRaReceive);      // needs DIO0 wired to G26
    LoRa.receive();                     // stay in receive mode all the time
  }
  Serial.println(loraOk ? "LoRa: OK, listening for Node 2" : "LoRa: FAILED (own readings still sent)");
}

void loop() {
  float soil = readSoilRaw();
  float tilt = readTiltDeg();
  Serial.printf("{\"id\":%d,\"soil\":%.0f,\"tilt\":%.2f,\"mpu\":%d}\n", NODE_ID, soil, tilt, mpuOk ? 1 : 0);

  // wait for the next reading, but keep serving LoRa packets and buzzer commands
  uint32_t t0 = millis();
  while (millis() - t0 < SEND_MS - 100) {
    printRemote();
    readCommands();
    driveBuzzer();
    delay(5);
  }
}