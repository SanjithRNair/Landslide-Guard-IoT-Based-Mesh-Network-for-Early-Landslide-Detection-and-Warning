# Landslide-Guard-IoT-Based-Mesh-Network-for-Early-Landslide-Detection-and-Warning
LandslideGuard: low-cost IoT landslide early-warning system. ESP32 nodes with MPU-6050 tilt and soil-moisture sensors send readings over LoRa (433 MHz) to a gateway. A Python dashboard computes a weighted risk score (NORMAL/WATCH/ALARM, with hysteresis) and triggers a local buzzer. No cellular or internet needed at the slope.


# LandslideGuard

A low-cost, LoRa-based early-warning system for rain-triggered landslides. Battery-class ESP32 nodes measure **slope tilt** and **soil moisture**, send compact readings over **LoRa (433 MHz)** to a gateway, and a Python dashboard turns them into a single **risk score** with a local **buzzer alarm**. No cellular, internet or satellite link is needed at the slope.

> **Status: prototype.** The thresholds and weights are starting values and have not been validated on a real slope. Do not rely on this system to protect people until it has been calibrated and field-tested.

## Why

Hamlets below unstable slopes often get little or no warning. Research deployments (for example the Amrita network at Munnar, Kerala) work well but depend on deep-earth probes, satellite backhaul and a remote analysis centre. LandslideGuard trades sensing depth for cost and independence: two ESP32 boards, a few cheap sensors, and a laptop next to the gateway.

## How it works

```
 Subordinate node (ESP32)                 Gateway (ESP32)                Laptop
 soil probe + MPU-6050 tilt  --LoRa-->  receives + own soil probe --USB--> app.py
 sends an 11-byte packet                prints one JSON line each         risk score, dashboard,
                                        drives the buzzer  <--USB--       CSV log, buzzer command
```

1. The **subordinate node** (`lora_tx.ino`) reads soil moisture and tilt and sends a LoRa packet.
2. The **gateway** (`gateway.ino`) receives it, reads its own soil probe, and prints one JSON line per reading over USB.
3. **`app.py`** converts the readings, computes the risk score, sets the state (NORMAL / WATCH / ALARM), serves a web dashboard and tells the gateway to sound the buzzer during an alarm.

Serial data format (gateway to laptop):

```
{"id":1,"soil":2843,"tilt":3.20,"mpu":1}
{"id":2,"soil":3010,"tilt":0.80,"mpu":1,"rssi":-61,"seq":17}
```

LoRa packet (11 bytes): `magic 0xB4 | id | seq (uint16) | soil (uint16) | tilt (float) | mpu flag`. Both boards use sync word `0x5A` and CRC.

## Risk model

Each input is scaled to 0-1, then combined as a weighted sum:

```
M = average of the two probes' moisture   (moisture = (DRY - raw) / (DRY - WET))
R = (M now - M 30 min ago) / 0.30         (moisture rise)
T = subordinate tilt in degrees / 20      (gateway tilt is not used)

Risk score S = 0.1 * M + 0.1 * R + 0.8 * T
```

| State | Condition |
|---|---|
| NORMAL | S < 0.40 |
| WATCH | 0.40 <= S <= 0.65 |
| ALARM | S > 0.65, and it clears only when S < 0.50 (hysteresis) |

Tilt dominates, so wet soil alone can never raise an alert. Wetter and faster-rising soil lowers the tilt needed:

| Soil | WATCH at | ALARM at |
|---|---|---|
| Dry, steady | 10 deg | 16.3 deg |
| Wet, steady | 7.5 deg | 13.8 deg |
| Wet and rising | 5 deg | 11.3 deg |

If the subordinate stops reporting, or its tilt sensor fails, the dashboard shows "No data" instead of a false "normal".

## Hardware

| Part | Qty | Notes |
|---|---|---|
| ESP32 dev board (38-pin) | 2 | One gateway, one subordinate node |
| Ra-02 (SX1278) LoRa module, 433 MHz | 2 | 3.3 V only; antenna must be attached before power |
| 433 MHz antenna (U.FL) | 2 | |
| MPU-6050 (GY-521) | 2 | Tilt; the gateway's own tilt is ignored |
| Capacitive soil moisture sensor v1.2 | 2 | Calibrate each probe |
| Buzzer module (3-pin) | 1 | Gateway only; active or passive, see `BUZZER_PASSIVE` |
| 100 uF + 100 nF capacitors | 2 each | Next to each Ra-02 3.3 V pin |

### Pin connections (both boards)

| Device pin | ESP32 pin |
|---|---|
| Ra-02 3.3V / GND | 3V3 / GND |
| Ra-02 SCK / MISO / MOSI | G18 / G19 / G23 |
| Ra-02 NSS / RST / DIO0 | G5 / G14 / G26 |
| MPU-6050 SDA / SCL | G21 / G22 (VCC to 3V3) |
| Soil probe AOUT | G34 (power from 3V3) |
| Buzzer S / middle / - (gateway only) | G25 / V5 / GND |

## Setup

**Firmware (Arduino IDE)**
1. Install the ESP32 board package and the **LoRa** library by Sandeep Mistry.
2. Flash `gateway.ino` to the gateway and `lora_tx.ino` to the subordinate node.
3. In `gateway.ino`, set `BUZZER_PASSIVE` to `1` for a passive buzzer (e.g. KY-006) or `0` for an active one (e.g. KY-012).
4. Keep each board still for about a second after reset: that position is the zero-tilt reference.

**Dashboard (Python 3)**
```
pip install flask pyserial
python app.py --list-ports          # find the gateway's port
python app.py --port COM3           # run with the gateway on COM3
python app.py --demo                # made-up data, no hardware needed
python app.py --port COM3 --rate-window 30   # bench test: rise over 30 s instead of 30 min
```
Open http://127.0.0.1:5000. Close the Arduino Serial Monitor first, because only one program can use the port.

## Calibration

Capacitive probes differ from unit to unit. Read each probe in air (dry) and in water to the marked line (wet), then set the values in `app.py`:

```python
NODE_CAL = {1: (3000, 1200), 2: (3000, 1250)}   # example numbers: use your own (dry, wet) raw readings
```

Other settings at the top of `app.py`: `W_M, W_R, W_T` (weights, keep the sum at 1), `TILT_MAX_DEG`, `DTH_MAX`, `RATE_WINDOW_S`, `WATCH_AT`, `ALARM_AT`, `CLEAR_BELOW`, `STALE_AFTER_S` (raise it to about 400 if you move to 5-minute reading cycles).

## Output

- **Dashboard:** status banner, tilt / moisture / rise / score cards, a scale with the thresholds, readings for both boards, a chart and an alert log.
- **CSV log:** every reading is appended to `slope_readings.csv` next to `app.py`.
- **Buzzer:** sounds during ALARM, and the **Test buzzer** button sounds it for 3 seconds. The gateway turns it off by itself if the laptop stops sending commands for 6 seconds.

## Limitations

- No rain gauge, so there is no rainfall lead time; moisture lags rain and flattens at saturation.
- Two nodes only: no mesh relaying or voting between nodes.
- A surface probe and a surface tilt sensor see only a small patch of the slope, with no pore-pressure or deep-movement sensing.
- The alarm depends on the laptop running `app.py`; SMS alerts and a gateway-side decision are future work.
- The 433 MHz band conditions must be checked against the WPC (India) notification before field deployment.
- Not tested outdoors, in rain, or on battery and solar power.

## Future work

Tipping-bucket rain gauge, more nodes with multi-hop relaying and 2-of-N voting, GSM/SMS alerts and a 110 dB siren, risk calculation on the gateway, solar power with weatherproof enclosures, an 865 MHz option, and validation against data from a real slope.

## License

Add a license of your choice (for example MIT).
