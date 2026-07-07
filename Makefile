# Makefile for GY-BN008x IMU Project

.PHONY: help setup install test-sim test-hw firmware-build firmware-upload firmware-monitor clean

help:
	@echo "GY-BN008x IMU Project - Available targets:"
	@echo ""
	@echo "  setup            - Create virtual environment"
	@echo "  install          - Install Python dependencies (in venv)"
	@echo "  test-sim         - Run visualization in simulation mode (no hardware)"
	@echo "  test-hw          - Run visualization with real hardware"
	@echo "  firmware-build   - Build STM32 firmware"
	@echo "  firmware-upload  - Flash firmware to STM32"
	@echo "  firmware-monitor - Monitor serial output from STM32"
	@echo "  clean            - Remove build artifacts"
	@echo ""

setup:
	@echo "Creating virtual environment..."
	python3 -m venv venv
	@echo "Virtual environment created. Activate with: source venv/bin/activate"

install:
	@echo "Installing Python dependencies..."
	@if [ ! -d "venv" ]; then echo "Error: venv not found. Run 'make setup' first."; exit 1; fi
	. venv/bin/activate && pip install -r python/requirements.txt

test-sim:
	@echo "Running visualization in simulation mode..."
	@if [ ! -d "venv" ]; then echo "Error: venv not found. Run 'make setup install' first."; exit 1; fi
	. venv/bin/activate && python test_visualization.py

test-hw:
	@echo "Running visualization with hardware..."
	@if [ ! -d "venv" ]; then echo "Error: venv not found. Run 'make setup install' first."; exit 1; fi
	. venv/bin/activate && python python/imu_visualizer.py

firmware-build:
	@echo "Building STM32 firmware..."
	cd firmware && pio run

firmware-upload:
	@echo "Uploading firmware to STM32..."
	cd firmware && pio run -t upload

firmware-monitor:
	@echo "Monitoring serial output..."
	cd firmware && pio device monitor

clean:
	@echo "Cleaning build artifacts..."
	cd firmware && pio run -t clean
	find . -type d -name __pycache__ -exec rm -rf {} + 2>/dev/null || true
	find . -type f -name "*.pyc" -delete 2>/dev/null || true
