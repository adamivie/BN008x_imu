"""
IMU Reader - Serial interface for BNO08x data from STM32F411

Reads quaternion data packets from STM32 via USB Serial.
Protocol: [0xAA] [0x55] [qw] [qx] [qy] [qz] [CRC]
"""

import serial
import serial.tools.list_ports
import struct
import time
import threading
from typing import Optional, Tuple, Callable
import logging

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class IMUReader:
    """Read and parse BNO08x quaternion data from STM32 via serial"""
    
    HEADER = b'\xAA\x55'
    PACKET_SIZE_SINGLE = 19  # 2 (header) + 16 (4 floats) + 1 (CRC)
    PACKET_SIZE_DUAL = 35    # 2 (header) + 32 (8 floats) + 1 (CRC)
    PACKET_SIZE = 35         # Default to dual mode
    
    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, dual_mode: bool = True):
        """
        Initialize IMU reader
        
        Args:
            port: Serial port path (e.g., '/dev/ttyUSB0', 'COM3'). Auto-detect if None.
            baudrate: Serial communication speed (default: 115200)
            dual_mode: If True, expect dual quaternion packets (35 bytes)
        """
        self.port = port
        self.baudrate = baudrate
        self.serial = None
        self.running = False
        self.thread = None
        self.callback = None
        self.dual_mode = dual_mode
        self.PACKET_SIZE = self.PACKET_SIZE_DUAL if dual_mode else self.PACKET_SIZE_SINGLE
        
        # Latest orientation data (base and payload for dual mode)
        self.quaternion = (1.0, 0.0, 0.0, 0.0)  # w, x, y, z (base/single)
        self.quaternion_payload = (1.0, 0.0, 0.0, 0.0)  # w, x, y, z (payload)
        self.last_update = 0.0
        self.packet_count = 0
        self.error_count = 0
        
    def find_port(self) -> Optional[str]:
        """Auto-detect STM32 serial port"""
        ports = serial.tools.list_ports.comports()
        
        # Look for STM32 VID/PID or common identifiers
        for port in ports:
            logger.info(f"Found port: {port.device} - {port.description}")
            # Check VID for STM32 (0x0483)
            if port.vid == 0x0483:
                logger.info(f"Selected STM32 port by VID: {port.device}")
                return port.device
            # STM32 Virtual COM Port or Black Pill
            if 'STM32' in port.description or 'STLink' in port.description or 'BLACKPILL' in port.description:
                logger.info(f"Selected STM32 port: {port.device}")
                return port.device
            # USB CDC devices (common for STM32 USB)
            if 'CDC' in port.description and 'ACM' in port.device:
                logger.info(f"Selected CDC device: {port.device}")
                return port.device
                
        # Fallback: return first available port
        if ports:
            logger.warning(f"No STM32 detected, using first port: {ports[0].device}")
            return ports[0].device
            
        return None
        
    def connect(self) -> bool:
        """Connect to serial port"""
        if not self.port:
            self.port = self.find_port()
            
        if not self.port:
            logger.error("No serial port found")
            return False
            
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=1.0,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE
            )
            logger.info(f"Connected to {self.port} at {self.baudrate} baud")
            time.sleep(2.0)  # Wait for serial initialization
            self.serial.reset_input_buffer()
            return True
            
        except serial.SerialException as e:
            logger.error(f"Failed to connect: {e}")
            return False
            
    def disconnect(self):
        """Close serial connection"""
        if self.serial and self.serial.is_open:
            self.serial.close()
            logger.info("Serial connection closed")
            
    def calculate_crc(self, data: bytes) -> int:
        """Simple XOR checksum"""
        crc = 0
        for byte in data:
            crc ^= byte
        return crc
        
    def parse_packet(self, packet: bytes) -> Optional[Tuple[float, float, float, float]]:
        """
        Parse quaternion packet (single or dual mode)
        
        Returns:
            (w, x, y, z) base quaternion tuple, or None if invalid
            Also updates self.quaternion_payload in dual mode
        """
        if len(packet) != self.PACKET_SIZE:
            return None
            
        # Verify header
        if packet[:2] != self.HEADER:
            return None
            
        if self.dual_mode:
            # Dual mode: 8 floats (base + payload)
            try:
                qw1, qx1, qy1, qz1, qw2, qx2, qy2, qz2 = struct.unpack('<ffffffff', packet[2:34])
            except struct.error:
                return None
                
            # Verify CRC
            calculated_crc = self.calculate_crc(packet[2:34])
            received_crc = packet[34]
            
            if calculated_crc != received_crc:
                logger.debug(f"CRC mismatch: calc={calculated_crc:02X}, recv={received_crc:02X}")
                return None
            
            # Store payload quaternion
            self.quaternion_payload = (qw2, qx2, qy2, qz2)
            return (qw1, qx1, qy1, qz1)
        else:
            # Single mode: 4 floats
            try:
                qw, qx, qy, qz = struct.unpack('<ffff', packet[2:18])
            except struct.error:
                return None
                
            # Verify CRC
            calculated_crc = self.calculate_crc(packet[2:18])
            received_crc = packet[18]
            
            if calculated_crc != received_crc:
                logger.debug(f"CRC mismatch: calc={calculated_crc:02X}, recv={received_crc:02X}")
                return None
                
            return (qw, qx, qy, qz)
        
    def read_loop(self):
        """Continuous read loop (runs in separate thread)"""
        buffer = bytearray()
        
        while self.running and self.serial and self.serial.is_open:
            try:
                # Read available data
                if self.serial.in_waiting > 0:
                    chunk = self.serial.read(self.serial.in_waiting)
                    buffer.extend(chunk)
                    
                # Look for complete packets
                while len(buffer) >= self.PACKET_SIZE:
                    # Find header
                    header_idx = buffer.find(self.HEADER)
                    
                    if header_idx == -1:
                        # No header found, clear old data
                        buffer.clear()
                        break
                        
                    # Remove data before header
                    if header_idx > 0:
                        buffer = buffer[header_idx:]
                        
                    # Check if we have a complete packet
                    if len(buffer) >= self.PACKET_SIZE:
                        packet = bytes(buffer[:self.PACKET_SIZE])
                        buffer = buffer[self.PACKET_SIZE:]
                        
                        # Parse and update
                        quat = self.parse_packet(packet)
                        if quat:
                            self.quaternion = quat
                            self.last_update = time.time()
                            self.packet_count += 1
                            
                            if self.callback:
                                self.callback(quat)
                        else:
                            self.error_count += 1
                    else:
                        break
                        
                time.sleep(0.001)  # Small delay to prevent CPU spinning
                
            except serial.SerialException as e:
                logger.error(f"Serial read error: {e}")
                break
            except Exception as e:
                logger.error(f"Unexpected error in read loop: {e}")
                break
                
    def start(self, callback: Optional[Callable] = None) -> bool:
        """
        Start reading IMU data
        
        Args:
            callback: Optional function called with each new quaternion (w, x, y, z)
        """
        if not self.serial or not self.serial.is_open:
            if not self.connect():
                return False
                
        self.callback = callback
        self.running = True
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
        logger.info("IMU reader started")
        return True
        
    def stop(self):
        """Stop reading IMU data"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=2.0)
        self.disconnect()
        logger.info("IMU reader stopped")
        
    def get_quaternion(self) -> Tuple[float, float, float, float]:
        """Get latest quaternion (w, x, y, z)"""
        return self.quaternion
        
    def get_stats(self) -> dict:
        """Get connection statistics"""
        age = time.time() - self.last_update if self.last_update > 0 else float('inf')
        return {
            'packets': self.packet_count,
            'errors': self.error_count,
            'data_age': age,
            'connected': self.serial and self.serial.is_open if self.serial else False
        }


def main():
    """Test the IMU reader"""
    def print_quat(q):
        w, x, y, z = q
        print(f"Quaternion: w={w:+.4f} x={x:+.4f} y={y:+.4f} z={z:+.4f}")
        
    reader = IMUReader()
    
    if reader.start(callback=print_quat):
        print("Reading IMU data... Press Ctrl+C to stop")
        try:
            while True:
                time.sleep(1.0)
                stats = reader.get_stats()
                print(f"Stats: {stats['packets']} packets, {stats['errors']} errors, "
                      f"age: {stats['data_age']:.2f}s")
        except KeyboardInterrupt:
            print("\nStopping...")
        finally:
            reader.stop()
    else:
        print("Failed to start IMU reader")


if __name__ == '__main__':
    main()
