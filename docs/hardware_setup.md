# Hardware Setup Guide

## GY-BN008x IMU Module

### Overview
The GY-BN008x is an IMU module featuring the BNO085/BNO086 sensor from CEVA (formerly Hillcrest Labs). It provides 9-axis sensor fusion with on-chip processing.

### Specifications
- **Sensor**: BNO085 or BNO086
- **Interface**: I2C or UART
- **Supply Voltage**: 3.3V (5V tolerant on some versions)
- **I2C Address**: 0x4A (default) or 0x4B
- **Update Rate**: Up to 400 Hz
- **Outputs**: Quaternion, Euler angles, linear acceleration, gyro, magnetometer

### Pin Configuration

#### GY-BN008x Pinout
```
  ┌─────────────┐
  │   GY-BN008x │
  │             │
  │  ●VCC   GND●│
  │  ●SDA   SCL●│
  │  ●PS0   INT●│
  │  ●PS1   RST●│
  └─────────────┘
```

#### Pin Descriptions
- **VCC**: 3.3V power supply
- **GND**: Ground
- **SDA**: I2C data line (requires pull-up)
- **SCL**: I2C clock line (requires pull-up)
- **PS0**: Protocol select 0 (I2C mode: GND)
- **PS1**: Protocol select 1 (I2C mode: VCC)
- **INT**: Interrupt output (optional)
- **RST**: Reset input (optional)

#### Protocol Selection
| PS1 | PS0 | Mode           |
|-----|-----|----------------|
| 0   | 0   | UART-RVC       |
| 0   | 1   | I2C (0x4B)     |
| 1   | 0   | UART           |
| 1   | 1   | I2C (0x4A)     |

**For this project**: PS1=VCC, PS0=GND → I2C mode @ 0x4A

## STM32F411 Black Pill

### Pinout
```
                 STM32F411CEU6 Black Pill
                 ┌───────────────────┐
             3V3 │●1              40●│ VBAT
             GND │●2              39●│ 3V3
            5V   │●3              38●│ GND
          PB12   │●4              37●│ 5V
          PB13   │●5              36●│ PB11
          PB14   │●6              35●│ PB10
          PB15   │●7              34●│ PB2
          PA8    │●8              33●│ PB1
          PA9    │●9              32●│ PB0
          PA10   │●10             31●│ PA7
          PA11   │●11             30●│ PA6
          PA12   │●12             29●│ PA5
          PA15   │●13             28●│ PA4
          PB3    │●14             27●│ PA3
          PB4    │●15             26●│ PA2
          PB5    │●16             25●│ PA1
          PB6    │●17             24●│ PA0
          PB7    │●18             23●│ PC15
     I2C1_SCL→PB8│●19             22●│ PC14
     I2C1_SDA→PB9│●20             21●│ PC13 (LED)
                 └───────────────────┘
                      USB
```

### I2C1 Pins
- **PB8**: I2C1_SCL
- **PB9**: I2C1_SDA
- Internal pull-ups enabled in firmware

### Power
- **3.3V output**: Can supply ~200mA (sufficient for IMU)
- **5V input**: Via USB or pin

## Wiring Diagram

```
    STM32F411 Black Pill          GY-BN008x IMU
    ┌─────────────────┐           ┌─────────────┐
    │                 │           │             │
    │  3V3 (pin 1)●───┼───────────┼──●VCC       │
    │  GND (pin 2)●───┼───┬───────┼──●GND       │
    │                 │   │       │  ●SDA───────┼───●PB9 (pin 20)
    │                 │   │       │  ●SCL───────┼───●PB8 (pin 19)
    │                 │   │       │  ●PS0───────┼───┘
    │                 │   │       │  ●PS1───────┼───┐
    │                 │   │       │  ●INT (NC)  │   │
    │                 │   │       │  ●RST (NC)  │   │
    │  5V (USB)   ●───┘   │       └─────────────┘   │
    │                     └─────────────────────────┘
    └─────────────────┘
         USB-C
```

## Assembly Instructions

### 1. Solder Headers (if needed)
- Solder 2x20 pin headers to STM32F411 Black Pill
- Solder 1x8 pin headers to GY-BN008x module

### 2. Connect Power
1. **3.3V**: STM32 pin 1 → IMU VCC
2. **GND**: STM32 pin 2 → IMU GND
3. **PS0**: Connect to GND (I2C mode)
4. **PS1**: Connect to 3.3V (I2C mode)

### 3. Connect I2C
1. **SCL**: STM32 PB8 (pin 19) → IMU SCL
2. **SDA**: STM32 PB9 (pin 20) → IMU SDA

⚠️ **Note**: Some GY-BN008x modules have built-in pull-up resistors. If not, add 4.7kΩ pull-ups to 3.3V on both SDA and SCL lines.

### 4. Connect USB
- Connect STM32F411 to PC via USB-C cable
- The STM32 will power the IMU and provide USB serial communication

## Verification

### Hardware Check
1. **Power LED**: IMU power LED should illuminate when connected
2. **Continuity**: Use multimeter to verify all connections
3. **I2C Address**: Use I2C scanner sketch to verify 0x4A address

### Firmware Upload
```bash
cd firmware
pio run -t upload
```

### Monitor Serial Output
```bash
pio device monitor
```

Expected output:
```
========================================
GY-BN008x IMU Reader - STM32F411
========================================
I2C initialized at 400 kHz
Initializing BNO08x...
BNO08x detected!
Sensor configured for 100 Hz updates
BNO08x initialized successfully
Starting main loop...

Status: OK | Packets sent: 500 | Rate: 100 Hz
```

## Troubleshooting

### IMU Not Detected
- **Check power**: Measure 3.3V on VCC pin
- **Check connections**: Verify SDA/SCL wiring
- **Check PS0/PS1**: Must be correct for I2C mode
- **Try alternate address**: Change to 0x4B in firmware if using different PS0/PS1 setting

### Low Data Rate
- **Check I2C speed**: Should be 400 kHz
- **Check USB cable**: Use data-capable cable, not charge-only
- **Check CPU load**: Monitor should show ~100 Hz packet rate

### Noisy Data
- **Add capacitor**: 0.1µF ceramic cap near VCC/GND on IMU
- **Check ground**: Ensure solid ground connection
- **Cable length**: Keep I2C wires short (<15cm)

## Dual IMU Setup (Future)

For the full closed-loop PTU system, you'll need two IMUs:

### Base IMU (Reference)
- Mounted on fixed base/platform
- Provides reference orientation

### Payload IMU (Sensor)
- Mounted on PTU gimbal
- Tracks actual pointing direction

### Wiring
Use I2C multiplexer (TCA9548A) or assign different I2C addresses:
- Base IMU: 0x4A (PS1=1, PS0=1)
- Payload IMU: 0x4B (PS1=0, PS0=1)

## Safety Notes

⚠️ **Important**:
- Do NOT connect 5V directly to IMU (3.3V only)
- Verify all connections before powering on
- Use ESD precautions when handling modules
- Keep I2C wires twisted and short to reduce noise
