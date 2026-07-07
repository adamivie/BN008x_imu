# Quick Start Guide

## Test Without Hardware (Simulation Mode)

1. Create and activate virtual environment:
```bash
python3 -m venv venv
source venv/bin/activate
```

2. Install Python dependencies:
```bash
pip install -r python/requirements.txt
```

3. Run the simulation:
```bash
python test_visualization.py
```

You should see a 3D window with a rotating colored cube. This demonstrates the visualization without requiring any hardware.

## Test With Hardware

### Step 1: Wire the Hardware

Follow the wiring diagram in [docs/hardware_setup.md](docs/hardware_setup.md):
- Connect GY-BN008x to STM32F411 via I2C (PB8/PB9)
- Set PS0=GND, PS1=3.3V for I2C mode
- Connect STM32 to PC via USB

### Step 2: Flash Firmware

Install PlatformIO if not already installed (within virtual environment):
```bash
source venv/bin/activate
pip install platformio
```

Build and upload firmware:
```bash
cd firmware
pio run -t upload
```

Monitor the serial output to verify:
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
```

### Step 3: Run Visualization
 (from project root with venv activated):
```bash
source venv/bin/activate
python python/ython
python imu_visualizer.py
```

The 3D cube should now move in real-time based on your IMU orientation!

## Controls

- **ESC** or **Q**: Quit application
- **S**: Toggle simulation mode (for testing)

## Troubleshooting

### "No serial port found"
- Check USB connection
- Check that no other program is using the serial port
- Try specifying port manually: `python imu_visualizer.py --port /dev/ttyACM0`

### "Failed to find BNO08x sensor"
- Check I2C wiring (SDA, SCL)
- Verify PS0=GND, PS1=3.3V
- Check 3.3V power supply
- See detailed troubleshooting in [docs/hardware_setup.md](docs/hardware_setup.md)

### Cube not moving smoothly
- Check data rate in serial monitor (should be ~100 Hz)
- Try different USB cable (not charge-only)
- Check for I2C errors in serial output

## Next Steps

Once the single IMU demo is working:

1. **Add second IMU**: For dual IMU system (base + payload)
2. **Integrate FLIR PTU**: Add pan/tilt control via FLIR SDK
3. **Implement closed-loop control**: Use IMU feedback to stabilize PTU
4. **Add coordinate transforms**: Calculate relative orientations

See [README.md](README.md) for the full system architecture.
