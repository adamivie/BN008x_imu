#!/bin/bash
# Quick demo launcher - runs visualization in simulation mode

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$SCRIPT_DIR"

echo "========================================"
echo "GY-BN008x IMU Demo - Simulation Mode"
echo "========================================"
echo ""

# Check if venv exists
if [ ! -d "venv" ]; then
    echo "Virtual environment not found. Creating..."
    python3 -m venv venv
    echo ""
fi

# Activate venv
echo "Activating virtual environment..."
source venv/bin/activate

# Check if dependencies are installed
if ! python -c "import pygame" 2>/dev/null; then
    echo "Dependencies not installed. Installing..."
    pip install -q -r python/requirements.txt
    echo ""
fi

echo "Starting 3D visualization..."
echo "Press ESC or Q to quit"
echo ""

# Run the visualizer
python test_visualization.py
