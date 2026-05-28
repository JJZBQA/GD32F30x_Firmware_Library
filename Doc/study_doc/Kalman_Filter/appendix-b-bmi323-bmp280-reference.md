# Appendix B — BMI323 & BMP280 Sensor Reference

> **Purpose:** Technical specifications, register maps, and usage notes for the sensors used in the Kalman Filter fusion system.

---

## B.1 BMI323 — 6-Axis IMU (Bosch Sensortec)

### Overview

```
Part:       BMI323 (BST-BMI323)
Type:       6-axis IMU (3-axis accelerometer + 3-axis gyroscope)
Interface:  I2C (up to 3.4MHz) or SPI (up to 10MHz)
Supply:     1.71V - 3.6V (VDDIO), 1.65V - 3.6V (VDD)
Temperature: -40°C to +85°C
Package:    LGA 14 (2.5×3.0×0.83mm)
```

### Key Features

| Feature | Specification |
|---------|---------------|
| Accelerometer | ±2g, ±4g, ±8g, ±16g configurable |
| Gyroscope | ±125, ±250, ±500, ±1000, ±2000 °/s configurable |
| ODR (Output Data Rate) | Accel: 0.98Hz - 1600Hz<br>Gyro: 976Hz - 6400Hz |
| FIFO | 1024 bytes (up to 8192 samples) |
| Self-test | Built-in for accel and gyro |
| Features | Step counter, tap, tilt, any/no motion, orientation |
| Noise | Accel: 120 μg/√Hz (typ)<br>Gyro: 0.013 °/s/√Hz (typ) |

### Pinout (LGA 14)

```
    +-------------------+
    | * 1  2  3  4  5 * |
    | 6  7  8  9 10 11 12 |
    | 13 14             |
    +-------------------+
    
Pin 1:  CSB    — Chip Select (SPI)
Pin 2:  SCK    — SPI Clock
Pin 3:  SDI    — SPI Data In (MOSI)
Pin 4:  SDO    — SPI Data Out (MISO) / I2C Address
Pin 5:  INT1   — Interrupt 1 (output)
Pin 6:  INT2   — Interrupt 2 (output)
Pin 7:  VDDIO  — I/O Supply (1.71-3.6V)
Pin 8:  GNDIO  — I/O Ground
Pin 9:  VDD    — Core Supply (1.65-3.6V)
Pin 10: GND    — Core Ground
Pin 11: PS     — Protocol Select (0=SPI, 1=I2C)
Pin 12: SDA    — I2C Data / SPI Data 2 (not used in SPI mode)
Pin 13: SCL    — I2C Clock / SPI Data 3 (not used in SPI mode)
Pin 14: GNDIO  — I/O Ground
```

### SPI Interface

```
Mode:       SPI Mode 0 (CPOL=0, CPHA=0)
Max Speed:  10 MHz (with 1.8V VDDIO)
CS:         Active low
Frame:      8-bit or 16-bit (configurable)
Addressing: Register address sent first, then data
```

**SPI Read Sequence:**
```
1. CS = LOW
2. Send: reg_addr | 0x80  (MSB=1 for read)
3. Send: dummy byte (0x00) to generate clock
4. Receive: data byte
5. For multi-byte: continue sending dummy bytes
6. CS = HIGH
```

**SPI Write Sequence:**
```
1. CS = LOW
2. Send: reg_addr & 0x7F  (MSB=0 for write)
3. Send: data byte(s)
4. CS = HIGH
```

### Important Registers

```
Address  Name              Description
-------  ----------------  ------------------------------------------
0x00     CHIP_ID           Chip ID (expected: 0x0043)
0x02     ERR_REG           Error register
0x03     STATUS            Status register
0x04     ACC_DATA_X_LSB    Accel X LSB (14-bit, 2's complement)
0x06     ACC_DATA_Y_LSB    Accel Y LSB
0x08     ACC_DATA_Z_LSB    Accel Z LSB
0x0A     GYR_DATA_X_LSB    Gyro X LSB (16-bit, 2's complement)
0x0C     GYR_DATA_Y_LSB    Gyro Y LSB
0x0E     GYR_DATA_Z_LSB    Gyro Z LSB
0x10     ACC_CONF          Accel config (ODR, bandwidth)
0x11     ACC_RANGE         Accel range (±2g/4g/8g/16g)
0x12     GYR_CONF          Gyro config (ODR)
0x13     GYR_RANGE         Gyro range (±125 to ±2000 °/s)
0x40     FIFO_CONFIG_0     FIFO configuration
0x41     FIFO_CONFIG_1     FIFO watermark
0x42     FIFO_DATA         FIFO data (auto-increment)
0x7E     CMD               Command register (soft reset, etc.)
```

### Accelerometer Configuration

**ACC_CONF (0x10):**
```
Bits 3:0  ODR (Output Data Rate)
  0x0A: 25/32 Hz (0.781 Hz)
  0x0B: 25/16 Hz (1.563 Hz)
  0x0C: 25/8 Hz  (3.125 Hz)
  0x0D: 25/4 Hz  (6.25 Hz)
  0x0E: 25/2 Hz  (12.5 Hz)
  0x0F: 25 Hz
  0x10: 50 Hz
  0x11: 100 Hz
  0x12: 200 Hz   ← Recommended for fusion
  0x13: 400 Hz
  0x14: 800 Hz
  0x15: 1600 Hz

Bits 7:4  BWP (Bandwidth)
  0x00: OSR4 (oversampling 4x)
  0x01: OSR2 (oversampling 2x)
  0x02: NORMAL (recommended)
  0x03: CIC (low power)
```

**ACC_RANGE (0x11):**
```
Value  Range    Sensitivity (LSB/g)
0x00   ±2g      16384
0x01   ±4g      8192
0x02   ±8g      4096
0x03   ±16g     2048   ← Recommended (good for ±2g shocks)
```

### Gyroscope Configuration

**GYR_CONF (0x12):**
```
Bits 3:0  ODR
  0x02: 2000 Hz
  0x03: 1000 Hz
  0x04: 400 Hz
  0x05: 200 Hz   ← Recommended
  0x06: 100 Hz
  0x07: 200 Hz (normal)
  0x08: 100 Hz (normal)
```

**GYR_RANGE (0x13):**
```
Value  Range        Sensitivity (LSB/°/s)
0x00   ±125 °/s    262.4
0x01   ±250 °/s    131.2
0x02   ±500 °/s    65.6
0x03   ±1000 °/s   32.8
0x04   ±2000 °/s   16.384   ← Recommended
```

### Accelerometer Conversion to m/s²

```c
// For ±16g range (sensitivity = 2048 LSB/g)
float ax_g = (float)raw_ax / 2048.0f;      // in g (gravity units)
float ax_mps2 = ax_g * 9.80665f;          // in m/s²

// Or combined:
float ax_mps2 = (float)raw_ax * 0.004788f; // 9.80665 / 2048
```

### Gyroscope Conversion to rad/s

```c
// For ±2000 °/s range (sensitivity = 16.384 LSB/°/s)
float gx_dps = (float)raw_gx / 16.384f;          // in °/s
float gx_radps = gx_dps * 0.017453292519943295f; // in rad/s

// Or combined:
float gx_radps = (float)raw_gx * 0.0001065264f;  // π/180 / 16.384
```

### BMI323 Initialization Sequence

```c
1. Read CHIP_ID (0x00) — verify it's 0x0043
2. Perform soft reset:
   Write 0xB6 to CMD register (0x7E)
   Wait 2ms
3. Configure accelerometer:
   Write 0x12 to ACC_CONF (200Hz, NORMAL mode)
   Write 0x03 to ACC_RANGE (±16g)
4. Configure gyroscope:
   Write 0x05 to GYR_CONF (200Hz, NORMAL mode)
   Write 0x04 to GYR_RANGE (±2000 °/s)
5. Enable sensors:
   Write to ACC_CONF or use select_sensor() API
```

### Self-Test

```c
// Accelerometer self-test:
// 1. Enable positive self-test: write 0x0D to ACC_CONF
// 2. Read accel data — should show ~+1g on selected axis
// 3. Enable negative self-test: write 0x09 to ACC_CONF  
// 4. Read accel data — should show ~-1g on selected axis

// Gyroscope self-test:
// Similar procedure — checks for mechanical resonance
```

---

## B.2 BMP280 — Barometric Pressure Sensor (Bosch Sensortec)

### Overview

```
Part:       BMP280
Type:       Absolute barometric pressure + temperature
Interface:  I2C (up to 3.4MHz) or SPI (up to 10MHz)
Supply:     1.71V - 3.6V
Temperature Range: -40°C to +85°C
Pressure Range: 300 hPa to 1100 hPa (0 to ~9000m altitude)
Package:    LGA 8 (2.0×2.5×0.95mm)
```

### Key Features

| Feature | Specification |
|---------|---------------|
| Pressure Resolution | 0.16 Pa (0.0016 hPa, ~0.016 m) in ultra-high-res mode |
| Pressure Accuracy | ±1 hPa (absolute), ±0.12 hPa (relative) |
| Temperature Resolution | 0.01°C |
| Temperature Accuracy | ±1.0°C (typical) |
| Noise (RMS) | 0.002 hPa (0.17 m altitude) in ultra-high-res mode |
| Standby Time | 0.5ms to 62.5ms |
| IIR Filter | Off, 2, 4, 8, 16 coefficients |

### Pinout (LGA 8)

```
    +-----------+
    | 1  2  3 4 |
    | 5  6  7 8 |
    +-----------+
    
Pin 1:  CSB    — Chip Select (SPI mode)
Pin 2:  SDI    — SPI Data In / I2C SDA
Pin 3:  SDO    — SPI Data Out / I2C Address
Pin 4:  SCK    — SPI Clock / I2C SCL
Pin 5:  SDO3   — SPI Data 3 (3-wire SPI)
Pin 6:  CSB2   — Chip Select 2 (dual SPI)
Pin 7:  VDDIO  — I/O Supply
Pin 8:  GND    — Ground
```

### I2C Address

```
SDO pin to VDDIO:  Address = 0x77
SDO pin to GND:    Address = 0x76   ← Used in our project
```

### Important Registers

```
Address  Name              Description
-------  ----------------  ------------------------------------------
0xD0     CHIP_ID           Chip ID (expected: 0x58)
0xE0     RESET             Soft reset (0xB6)
0xF4     CTRL_MEAS         Control measurement (mode, OSR)
0xF5     CONFIG            Config (standby, IIR filter, SPI)
0xF7     PRESS_MSB         Pressure MSB (20-bit, 0x00-0x02)
0xFA     TEMP_MSB          Temperature MSB (20-bit, 0x03-0x05)
0x88     CALIB_00..25      Calibration coefficients (24 bytes)
```

### Calibration Coefficients

```
The BMP280 has 18 calibration coefficients stored in EEPROM:

dig_T1:  unsigned 16-bit — fine temperature coefficient
        Used in temperature compensation
        
dig_T2:  signed 16-bit  — temperature coefficient
        dig_T3:  signed 16-bit  — temperature coefficient
        
dig_P1:  unsigned 16-bit — pressure coefficient
        dig_P2:  signed 16-bit  — pressure coefficient
        dig_P3:  signed 16-bit  — pressure coefficient
        dig_P4:  signed 16-bit  — pressure coefficient
        dig_P5:  signed 16-bit  — pressure coefficient
        dig_P6:  signed 16-bit  — pressure coefficient
        dig_P7:  signed 16-bit  — pressure coefficient
        dig_P8:  signed 16-bit  — pressure coefficient
        dig_P9:  signed 16-bit  — pressure coefficient
```

### Measurement Modes

**CTRL_MEAS Register (0xF4):**

```
Bits 7:6  Mode:
  00: Sleep mode
  01: Forced mode (take one measurement, return to sleep)
  10: Normal mode (continuous measurements)
  11: Forced mode (same as 01, reserved)

Bits 5:3  Pressure OSR (Oversampling):
  000: Skip measurement
  001: ×1   (low power, 3.2ms)
  010: ×2   (standard, 5.3ms)
  011: ×4   (high res, 8.5ms)
  100: ×8   (ultra-high res, 15.8ms)
  101: ×16  (ultra-high res, 28.4ms)

Bits 2:0  Temperature OSR:
  000: Skip measurement
  001: ×1   (low power, 3.2ms)
  010: ×2   (standard, 5.3ms)
  011: ×4   (high res, 8.5ms)
  100: ×8   (ultra-high res, 15.8ms)
  101: ×16  (ultra-high res, 28.4ms)
```

**Recommended Settings (our project):**
```c
Mode:        NORMAL (continuous)
Pressure OSR: ×16 (ultra-high resolution)
Temperature OSR: ×2 (standard, saves power)
IIR Filter:   OFF (or ×2 for extra noise reduction)
Standby:      0.5ms
```

### Pressure to Altitude Conversion

The barometric formula (International Standard Atmosphere):

```
h = 44330 * (1 - (P/P0)^(1/5.255))

Where:
  h   = altitude (meters)
  P   = measured pressure (hPa)
  P0  = sea level pressure (hPa) — typically 1013.25
  44330 = scale height constant
```

**Temperature-Compensated Formula (more accurate):**

```
h = -(T + 273.15) * R * ln(P/P0) / (M * g)

Where:
  T   = temperature (°C)
  R   = 8.31432 J/(mol·K) — universal gas constant
  M   = 0.0289644 kg/mol — molar mass of dry air
  g   = 9.80665 m/s² — gravitational acceleration
  ln  = natural logarithm
```

**C Implementation:**

```c
float altitude_abs(float pressure_hpa)
{
    float ratio = pressure_hpa / SEA_LEVEL_PRESSURE_HPA;
    return 44330.0f * (1.0f - powf(ratio, 0.190295f));
}

float altitude_rel_accurate(float pressure_hpa,
                           float ref_pressure_hpa,
                           float temp_c)
{
    float tk = temp_c + 273.15f;  /* Kelvin */
    float ratio = pressure_hpa / ref_pressure_hpa;
    return -tk * GAS_CONSTANT / (AIR_MOLAR_MASS * GRAVITY)
           * logf(ratio);
}
```

### BMP280 Initialization Sequence

```c
1. Read CHIP_ID (0xD0) — verify it's 0x58
2. Perform soft reset:
   Write 0xB6 to RESET register (0xE0)
   Wait 2ms
3. Read calibration coefficients (0x88-0xA1)
   Store in struct for compensation
4. Configure measurement:
   Write to CTRL_MEAS (0xF4):
   - Mode: NORMAL (0x03 << 5)
   - Pressure OSR: ×16 (0x05 << 2)
   - Temperature OSR: ×2 (0x02)
5. Configure filter:
   Write to CONFIG (0xF5):
   - IIR filter: OFF or ×2
   - Standby: 0.5ms
```

### Reading Measurements

```c
1. Wait for measurement completion
   (or poll STATUS register)
   
2. Read 3 bytes for pressure (0xF7-0xF9):
   press_raw = (msb << 12) | (lsb << 4) | (xlsb >> 4)
   
3. Read 3 bytes for temperature (0xFA-0xFC):
   temp_raw = (msb << 12) | (lsb << 4) | (xlsb >> 4)
   
4. Compensate using calibration coefficients:
   pressure_pa = bmp280_compensate_P_double(press_raw);
   temperature_c = bmp280_compensate_T_double(temp_raw);
   
5. Convert pressure to altitude:
   altitude_m = altitude_abs(pressure_pa / 100.0f);
```

### Typical Performance

| Condition | Value |
|-----------|-------|
| Noise (RMS, pressure) | 0.002 hPa (0.17 m) in ultra-high-res mode |
| Noise (RMS, altitude) | ±0.3 m typical, ±1.0 m worst case |
| Temperature drift | ±0.5 m/°C (pressure sensor) |
| Weather drift | ±3 hPa/day (10-30 m altitude change) |
| Response time | 26 ms (full measurement at ×16 OSR) |

### Altitude Noise Sources

```mermaid
flowchart TD
    subgraph "Sources of Altitude Noise"
        N1["Pressure sensor quantization<br/>±0.16 Pa = ±0.016 m"]
        N2["Atmospheric turbulence<br/>±0.5 m"]
        N3["Temperature drift<br/>±0.5 m/°C"]
        N4["Weather changes (barometric)"<br/>±10-30 m over hours"]
        N5["Vibration (mechanical)<br/>±1-5 m"]
    end
```

---

## B.3 Sensor Fusion: Choosing Parameters

### Matching Q and R to Sensor Characteristics

```
R_baro (measurement noise variance):
    Should match the variance of BMP280 altitude readings
    when device is stationary.
    
    Measure: Collect 100 samples, compute variance
    Typical: R_baro = 3-10 m² (σ = 1.7-3.2 m)
    Ultra-high-res mode: R_baro = 1-3 m² (σ = 1.0-1.7 m)

R_accel (measurement noise for angles):
    Should match variance of accel-derived angles
    when device is stationary.
    
    Typical: R_accel = 0.01-0.1 rad² (σ = 5.7-18°)
    (Accel angle noise is high due to vibration)

Q_gyro (process noise for attitude):
    Represents how much gyro bias drifts.
    
    Typical: Q_gyro = 0.0001-0.001 rad²/s
    (Gyro bias drift ~0.1-0.3 °/s per minute)

Q_alt, Q_vel (process noise for altitude KF):
    Q_alt: How much altitude can change without accel input
    Q_vel: How much velocity can change
    
    With accel input: Small (0.0001-0.001)
    Without accel input: Larger (0.1-1.0)
```

### Empirical Tuning Procedure

```
1. Device stationary on desk
   → Log raw BMP280 altitude for 60 seconds
   → Compute variance → set R_baro
   
2. Device stationary, log accel angles for 60s
   → Compute variance of atan2(ay, az) → set R_accel
   
3. Start with conservative Q values (small)
   → Q_gyro = 0.0001, Q_alt = 0.0001, Q_vel = 0.001
   
4. Test dynamic motions (lift, drop, tilt)
   → If filter lags: increase Q (trust measurements more)
   → If filter noisy: decrease Q (trust model more)
   
5. Repeat until satisfied
```

---

**Next:** Appendix C — Complete Code Listings

**[Next: Appendix C →](appendix-c-complete-code-listings.md)**