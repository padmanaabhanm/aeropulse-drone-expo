/*
 * AEROPULSE DRONE - RECEIVER / FLIGHT CONTROLLER (FINAL)
 * ESP8266 #2 - Onboard Drone
 *
 * Features:
 *   - MPU-6050 + complementary filter (roll/pitch/yaw)
 *   - VL53L0X ToF altitude hold + soft landing
 *   - PID (roll/pitch/yaw/alt), X-config mixing
 *   - In-flight acoustic scan (buzzer sweep + KY-037 echo)
 *   - Web dashboard at 192.168.4.1 (/data, /scan, /cmd)
 *   - Failsafe: no packet 500ms -> motors off
 *   - HC-05 Bluetooth serial mirror (9600 baud)
 *   - Material-aware acoustic spectrum
 */