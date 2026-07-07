# GY-BN008x IMU 3D Visualization Demo

Real-time 3D orientation visualization for GY-BN008x IMU sensors, designed as a stepping stone toward closed-loop FLIR D48E PTU control.

## Hardware

- **STM32F411** microcontroller
- **GY-BN008x** IMU module (BNO085/BNO086 sensor)
- **FLIR D48E** PTU (Pan-Tilt Unit) - for future integration

## Architecture

```
┌─────────────┐      I2C/UART      ┌──────────────┐     USB Serial    ┌─────────────────┐
│ GY-BN008x   │◄──────────────────►│  STM32F411   │◄─────────────────►│  Host PC        │
│ IMU Sensor  │                     │  Firmware    │                    │  Python Viz     │
└─────────────┘                     └──────────────┘                    └─────────────────┘
```

## Project Structure

```
BN008x_imu/
├── python/              # Host-side Python visualization
│   ├── imu_visualizer.py   # Main 3D visualization application
│   ├── imu_reader.py       # Serial interface to STM32
│   └── requirements.txt    # Python dependencies
├── firmware/            # STM32F411 firmware
│   ├── src/
│   │   ├── main.c
│   │   ├── bno08x.c        # BNO08x driver
│   │   └── bno08x.h
│   └── platformio.ini      # PlatformIO configuration
├── docs/                # Documentation
│   └── hardware_setup.md
└── README.md
```

## Quick Start

### Fastest Way (Simulation)
```bash
./demo.sh
```

### Step-by-Step Setup

1. **Create virtual environment**:

```bash
python3 -m venv venv
source venv/bin/activate
pip install -r python/requirements.txt
```

2. **Test without hardware** (simulation):
```bash
python test_visualization.py
```

3. **With hardware** - see [QUICKSTART.md](QUICKSTART.md) for full hardware setup.

## Hardware Setup

### STM32F411 Connection
- VCC → 3.3V
- GND → GND
- SCL → PB8 (I2C1_SCL)
- SDA → PB9 (I2C1_SDA)
- PS0 → GND (I2C mode)
- PS1 → VCC (I2C mode)

### 2. Flash STM32 Firmware

```bash
cd firmware
pio run -t upload
```

### 3. Run Python Visualization

```bash
cd python
pip install -r requirements.txt
python imu_visualizer.py
```

## Communication Protocol

STM32 streams IMU data via USB Serial (115200 baud) in binary format:

```
[0xAA] [0x55] [qw] [qx] [qy] [qz] [CRC]
```

- Header: 0xAA 0x55 (2 bytes)
- Quaternion: 4 floats (16 bytes) - w, x, y, z components
- CRC: 1 byte checksum

## Future Integration

This demo establishes the foundation for:
1. Dual IMU system (base + payload)
2. Closed-loop stabilization
3. FLIR D48E PTU control via SDK
4. Relative orientation tracking

## Dependencies

### Python
- pygame
- PyOpenGL
- pyserial
- numpy

### Firmware
- PlatformIO
- STM32Cube HAL
- Adafruit BNO08x library (or custom driver)

## License

MIT
