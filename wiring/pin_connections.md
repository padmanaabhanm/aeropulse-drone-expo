# AEROPULSE DRONE — WIRING & PIN CONNECTIONS
## Final Version (1020 Coreless Motors)

---

## POWER DISTRIBUTION
```
LiPo 7.4V (2S) 400mAh
  ├──→ Mini Buck Converter (Mini-360) → 5V rail
  │       ├──→ ESP8266 #2 (receiver) VCC
  │       ├──→ MPU-6050 VCC
  │       ├──→ VL53L0X VCC
  │       ├──→ 4-ch MOSFET Driver VCC
  │       ├──→ Piezo Buzzer VCC
  │       └──→ KY-037 VCC
  └──→ 4-ch MOSFET Driver Motor Power (7.4V direct)
```

---

## RECEIVER ESP8266 #2 (Onboard Drone)

### I2C Bus (SDA=D2, SCL=D1)
| Sensor | Pin | ESP8266 Pin |
|---|---|---|
| MPU-6050 SDA | SDA | D2 (GPIO4) |
| MPU-6050 SCL | SCL | D1 (GPIO5) |
| VL53L0X SDA | SDA | D2 (GPIO4) |
| VL53L0X SCL | SCL | D1 (GPIO5) |
| MPU-6050 VCC | 3.3V | 3.3V rail |
| MPU-6050 GND | GND | GND |
| VL53L0X VCC | 3.3V/5V | 5V rail |
| VL53L0X GND | GND | GND |

### Motor Driver (4-ch MOSFET)
| Motor | ESP8266 Pin | GPIO |
|---|---|---|
| FL (Front-Left) CW | D5 | GPIO14 |
| FR (Front-Right) CCW | D6 | GPIO12 |
| RL (Rear-Left) CCW | D7 | GPIO13 |
| RR (Rear-Right) CW | D8 | GPIO15 |

### Other Components
| Component | ESP8266 Pin | Notes |
|---|---|---|
| Piezo Buzzer | D3 (GPIO0) | PWM tone output |
| KY-037 Sound Sensor | A0 | Analog amplitude reading |
| Buzzer VCC | 5V | |
| KY-037 VCC | 5V | |
| KY-037 GND | GND | |

---

## TRANSMITTER ESP8266 #1 (Handheld Controller)
| Component | ESP8266 Pin | Notes |
|---|---|---|
| Joystick VRx | A0 | Analog X-axis |
| Joystick VRy | D5 (via mux) | Or use analog mux for second axis |
| Joystick SW (button) | D1 | |
| Button 1 (Takeoff/Land) | D2 | INPUT_PULLUP |
| Button 2 (Acoustic Scan) | D3 | INPUT_PULLUP |
| VCC | 3.3V | |
| GND | GND | |

---

## PROPELLER DIRECTION (CRITICAL)
```
        FRONT
    FL(CW)  FR(CCW)
       \      /
        \    /
         \  /
          \/
         /  \
        /    \
    RL(CCW) RR(CW)
        REAR
```
- FL and RR spin **Clockwise (CW)**
- FR and RL spin **Counter-Clockwise (CCW)**
- Use 2 CW + 2 CCW 1020 motors (or flip propellers to reverse thrust)

---

## CONNECTION CHECKLIST
- [ ] Buck converter output = 5.0V (measure with multimeter)
- [ ] MPU-6050 I2C responds (run I2C scanner sketch first)
- [ ] VL53L0X reads distance (test separately)
- [ ] All 4 motors spin correct direction
- [ ] Buzzer emits tone on Button 2
- [ ] KY-037 reads analog value on A0
- [ ] Transmitter connects to drone AP
- [ ] UDP packets received on receiver serial monitor
- [ ] All-in weight MUST be ≤ 65g (battery included)
- [ ] Trim foam board to minimum
- [ ] Shorten all wires, no connectors
- [ ] Weigh before final assembly

---

### Bluetooth (HC-05) — Serial Telemetry Mirror
| HC-05 Pin | ESP8266 Pin | Notes |
|---|---|---|
| VCC | 5V | |
| GND | GND | |
| TXD | D0 (RX) | HC-05 TX -> ESP RX |
| RXD | D4 (TX) | HC-05 RX <- ESP TX (via voltage divider 5V->3.3V) |
- Baud: 9600
- Mirrors all telemetry (DATA: JSON, ACOUSTIC: readings) over serial
- Laptop connects via BT COM port to read waves live
- All-in weight MUST be ≤ 65g (battery included)
- Trim foam board to minimum
- Shorten all wires, no connectors
- Weigh before final assembly
