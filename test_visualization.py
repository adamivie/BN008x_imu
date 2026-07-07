#!/usr/bin/env python3
"""
Quick test script for IMU visualization

Tests the visualization in simulation mode (no hardware required)
"""

import sys
import os

# Add python directory to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'python'))

from imu_visualizer import IMUVisualizer

def main():
    print("="*60)
    print("GY-BN008x IMU Visualizer - Simulation Test")
    print("="*60)
    print("\nThis will run the 3D visualizer in simulation mode.")
    print("No hardware is required for this test.\n")
    print("Press ESC or Q to quit")
    print("="*60 + "\n")
    
    input("Press Enter to start...")
    
    visualizer = IMUVisualizer(simulate=True)
    visualizer.run()

if __name__ == '__main__':
    main()
