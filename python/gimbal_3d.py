#!/usr/bin/env python3
"""
3D Pan-Tilt Gimbal Visualization
Displays real-time orientation from dual BNO08x IMUs

Base IMU (I2C1): Controls the base/pan platform
Payload IMU (I2C2): Controls the payload/tilt head

Usage: python gimbal_3d.py [--port /dev/ttyACM1]
"""

import sys
import struct
import threading
import time
import math
import argparse
from collections import deque

import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLU import *

import serial

# Window settings
WINDOW_WIDTH = 1200
WINDOW_HEIGHT = 800

# Colors
COLOR_BASE = (0.3, 0.3, 0.8)       # Blue base
COLOR_PAYLOAD = (0.8, 0.3, 0.3)   # Red payload
COLOR_AXIS_X = (1.0, 0.2, 0.2)
COLOR_AXIS_Y = (0.2, 1.0, 0.2)
COLOR_AXIS_Z = (0.2, 0.2, 1.0)
COLOR_GRID = (0.4, 0.4, 0.4)

class IMUData:
    """Thread-safe IMU data container"""
    def __init__(self):
        self.lock = threading.Lock()
        self.base_quat = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z
        self.payload_quat = [1.0, 0.0, 0.0, 0.0]
        self.rate_hz = 0
        self.connected = False
        self.packet_count = 0
        
    def update(self, base_q, payload_q):
        with self.lock:
            self.base_quat = list(base_q)
            self.payload_quat = list(payload_q)
            self.packet_count += 1
            
    def get(self):
        with self.lock:
            return self.base_quat.copy(), self.payload_quat.copy()


def serial_reader(port, imu_data, stop_event):
    """Background thread to read IMU packets"""
    try:
        ser = serial.Serial(port, 115200, timeout=0.5)
        imu_data.connected = True
        print(f"Connected to {port}")
        
        buffer = b''
        last_rate_time = time.time()
        packets_this_second = 0
        
        while not stop_event.is_set():
            data = ser.read(100)
            if data:
                buffer += data
                
                # Find and process packets
                while len(buffer) >= 35:
                    # Find sync header
                    idx = buffer.find(b'\xAA\x55')
                    if idx == -1:
                        buffer = buffer[-1:]  # Keep last byte
                        break
                    if idx > 0:
                        buffer = buffer[idx:]  # Skip to header
                    if len(buffer) < 35:
                        break
                        
                    # Parse packet
                    packet = buffer[2:35]
                    buffer = buffer[35:]
                    
                    base_q = struct.unpack('<4f', packet[0:16])
                    payload_q = struct.unpack('<4f', packet[16:32])
                    
                    # Validate quaternions (magnitude should be ~1)
                    base_mag = sum(x*x for x in base_q) ** 0.5
                    payload_mag = sum(x*x for x in payload_q) ** 0.5
                    
                    if 0.9 < base_mag < 1.1 and 0.9 < payload_mag < 1.1:
                        imu_data.update(base_q, payload_q)
                        packets_this_second += 1
                
                # Update rate
                now = time.time()
                if now - last_rate_time >= 1.0:
                    imu_data.rate_hz = packets_this_second
                    packets_this_second = 0
                    last_rate_time = now
                    
        ser.close()
    except Exception as e:
        print(f"Serial error: {e}")
        imu_data.connected = False


def quat_to_matrix(q):
    """Convert quaternion [w,x,y,z] to 4x4 OpenGL rotation matrix"""
    w, x, y, z = q
    
    # Normalize
    n = (w*w + x*x + y*y + z*z) ** 0.5
    if n < 0.0001:
        return [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]
    w, x, y, z = w/n, x/n, y/n, z/n
    
    # Build rotation matrix (column-major for OpenGL)
    return [
        1 - 2*y*y - 2*z*z,  2*x*y + 2*w*z,      2*x*z - 2*w*y,      0,
        2*x*y - 2*w*z,      1 - 2*x*x - 2*z*z,  2*y*z + 2*w*x,      0,
        2*x*z + 2*w*y,      2*y*z - 2*w*x,      1 - 2*x*x - 2*y*y,  0,
        0,                  0,                  0,                  1
    ]


def draw_box(sx, sy, sz, color):
    """Draw a 3D box centered at origin"""
    glColor3f(*color)
    
    hx, hy, hz = sx/2, sy/2, sz/2
    
    # Front
    glBegin(GL_QUADS)
    glVertex3f(-hx, -hy, hz)
    glVertex3f(hx, -hy, hz)
    glVertex3f(hx, hy, hz)
    glVertex3f(-hx, hy, hz)
    glEnd()
    
    # Back
    glBegin(GL_QUADS)
    glVertex3f(-hx, -hy, -hz)
    glVertex3f(-hx, hy, -hz)
    glVertex3f(hx, hy, -hz)
    glVertex3f(hx, -hy, -hz)
    glEnd()
    
    # Top
    glBegin(GL_QUADS)
    glVertex3f(-hx, hy, -hz)
    glVertex3f(-hx, hy, hz)
    glVertex3f(hx, hy, hz)
    glVertex3f(hx, hy, -hz)
    glEnd()
    
    # Bottom
    glBegin(GL_QUADS)
    glVertex3f(-hx, -hy, -hz)
    glVertex3f(hx, -hy, -hz)
    glVertex3f(hx, -hy, hz)
    glVertex3f(-hx, -hy, hz)
    glEnd()
    
    # Right
    glBegin(GL_QUADS)
    glVertex3f(hx, -hy, -hz)
    glVertex3f(hx, hy, -hz)
    glVertex3f(hx, hy, hz)
    glVertex3f(hx, -hy, hz)
    glEnd()
    
    # Left
    glBegin(GL_QUADS)
    glVertex3f(-hx, -hy, -hz)
    glVertex3f(-hx, -hy, hz)
    glVertex3f(-hx, hy, hz)
    glVertex3f(-hx, hy, -hz)
    glEnd()
    
    # Wireframe outline
    glColor3f(0.1, 0.1, 0.1)
    glLineWidth(2)
    glBegin(GL_LINE_LOOP)
    glVertex3f(-hx, -hy, hz)
    glVertex3f(hx, -hy, hz)
    glVertex3f(hx, hy, hz)
    glVertex3f(-hx, hy, hz)
    glEnd()
    glBegin(GL_LINE_LOOP)
    glVertex3f(-hx, -hy, -hz)
    glVertex3f(hx, -hy, -hz)
    glVertex3f(hx, hy, -hz)
    glVertex3f(-hx, hy, -hz)
    glEnd()


def draw_cylinder(radius, height, segments=16, color=(0.5, 0.5, 0.5)):
    """Draw a cylinder along Y axis"""
    glColor3f(*color)
    
    # Top circle
    glBegin(GL_TRIANGLE_FAN)
    glVertex3f(0, height/2, 0)
    for i in range(segments + 1):
        angle = 2 * math.pi * i / segments
        glVertex3f(radius * math.cos(angle), height/2, radius * math.sin(angle))
    glEnd()
    
    # Bottom circle
    glBegin(GL_TRIANGLE_FAN)
    glVertex3f(0, -height/2, 0)
    for i in range(segments + 1):
        angle = 2 * math.pi * i / segments
        glVertex3f(radius * math.cos(angle), -height/2, radius * math.sin(angle))
    glEnd()
    
    # Side
    glBegin(GL_QUAD_STRIP)
    for i in range(segments + 1):
        angle = 2 * math.pi * i / segments
        x = radius * math.cos(angle)
        z = radius * math.sin(angle)
        glVertex3f(x, height/2, z)
        glVertex3f(x, -height/2, z)
    glEnd()


def draw_parabolic_dish(radius, depth, segments=32, rings=16):
    """Draw a parabolic reflector dish (main reflector)"""
    glColor3f(0.85, 0.85, 0.9)  # Light gray/silver
    
    # Parabola: z = (x^2 + y^2) / (4*f) where f is focal length
    # We'll use depth to control the curve
    focal_length = radius * radius / (4 * depth)
    
    # Draw as triangle strips from center outward
    for ring in range(rings):
        r1 = radius * ring / rings
        r2 = radius * (ring + 1) / rings
        
        glBegin(GL_TRIANGLE_STRIP)
        for seg in range(segments + 1):
            angle = 2 * math.pi * seg / segments
            
            # Outer point
            x2 = r2 * math.cos(angle)
            y2 = r2 * math.sin(angle)
            z2 = -(x2*x2 + y2*y2) / (4 * focal_length)
            
            # Inner point
            x1 = r1 * math.cos(angle)
            y1 = r1 * math.sin(angle)
            z1 = -(x1*x1 + y1*y1) / (4 * focal_length)
            
            glVertex3f(x2, y2, z2)
            glVertex3f(x1, y1, z1)
        glEnd()
    
    # Dish rim
    glColor3f(0.3, 0.3, 0.35)
    glLineWidth(2)
    glBegin(GL_LINE_LOOP)
    for seg in range(segments):
        angle = 2 * math.pi * seg / segments
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        z = -(x*x + y*y) / (4 * focal_length)
        glVertex3f(x, y, z)
    glEnd()
    glLineWidth(1)


def draw_subreflector(radius, segments=16):
    """Draw a hyperbolic subreflector"""
    glColor3f(0.7, 0.7, 0.75)
    
    # Simplified as a small dome
    for ring in range(8):
        theta1 = math.pi/2 * ring / 8
        theta2 = math.pi/2 * (ring + 1) / 8
        
        glBegin(GL_TRIANGLE_STRIP)
        for seg in range(segments + 1):
            phi = 2 * math.pi * seg / segments
            
            # Upper ring
            x1 = radius * math.sin(theta1) * math.cos(phi)
            y1 = radius * math.sin(theta1) * math.sin(phi)
            z1 = -radius * math.cos(theta1)
            
            # Lower ring
            x2 = radius * math.sin(theta2) * math.cos(phi)
            y2 = radius * math.sin(theta2) * math.sin(phi)
            z2 = -radius * math.cos(theta2)
            
            glVertex3f(x1, y1, z1)
            glVertex3f(x2, y2, z2)
        glEnd()


def draw_feed_struts(dish_radius, strut_length, num_struts=4):
    """Draw support struts from dish to subreflector"""
    glColor3f(0.4, 0.4, 0.45)
    glLineWidth(3)
    
    for i in range(num_struts):
        angle = 2 * math.pi * i / num_struts + math.pi/4
        
        # Strut from dish rim to focal point
        x1 = dish_radius * 0.85 * math.cos(angle)
        y1 = dish_radius * 0.85 * math.sin(angle)
        z1 = -0.1  # Near dish surface
        
        x2 = 0
        y2 = 0
        z2 = strut_length
        
        glBegin(GL_LINES)
        glVertex3f(x1, y1, z1)
        glVertex3f(x2, y2, z2)
        glEnd()
    
    glLineWidth(1)


def draw_gregorian_dish(scale=1.0):
    """Draw a complete Gregorian satellite dish antenna"""
    glPushMatrix()
    glScalef(scale, scale, scale)
    
    # Main parabolic reflector
    draw_parabolic_dish(radius=0.8, depth=0.25, segments=48, rings=20)
    
    # Support struts
    draw_feed_struts(dish_radius=0.8, strut_length=0.6, num_struts=4)
    
    # Subreflector at focal point
    glPushMatrix()
    glTranslatef(0, 0, 0.55)
    draw_subreflector(radius=0.12, segments=16)
    glPopMatrix()
    
    # Feed horn behind subreflector (at dish center)
    glPushMatrix()
    glTranslatef(0, 0, -0.15)
    glColor3f(0.3, 0.3, 0.35)
    draw_cylinder(0.08, 0.15, 12, (0.35, 0.35, 0.4))
    glPopMatrix()
    
    # Mount bracket
    glPushMatrix()
    glTranslatef(0, 0, -0.3)
    draw_cylinder(0.15, 0.1, 8, (0.25, 0.25, 0.3))
    glPopMatrix()
    
    glPopMatrix()


def draw_axes(length=1.0):
    """Draw coordinate axes"""
    glLineWidth(3)
    
    # X axis (red)
    glColor3f(*COLOR_AXIS_X)
    glBegin(GL_LINES)
    glVertex3f(0, 0, 0)
    glVertex3f(length, 0, 0)
    glEnd()
    
    # Y axis (green)
    glColor3f(*COLOR_AXIS_Y)
    glBegin(GL_LINES)
    glVertex3f(0, 0, 0)
    glVertex3f(0, length, 0)
    glEnd()
    
    # Z axis (blue)
    glColor3f(*COLOR_AXIS_Z)
    glBegin(GL_LINES)
    glVertex3f(0, 0, 0)
    glVertex3f(0, 0, length)
    glEnd()
    
    glLineWidth(1)


def draw_grid(size=5, divisions=10):
    """Draw ground grid"""
    glColor3f(*COLOR_GRID)
    glLineWidth(1)
    
    step = size / divisions
    half = size / 2
    
    glBegin(GL_LINES)
    for i in range(divisions + 1):
        pos = -half + i * step
        # X direction lines
        glVertex3f(-half, 0, pos)
        glVertex3f(half, 0, pos)
        # Z direction lines
        glVertex3f(pos, 0, -half)
        glVertex3f(pos, 0, half)
    glEnd()


def draw_gimbal(base_quat, payload_quat):
    """Draw the pan-tilt gimbal with Gregorian dish"""
    
    # Ground reference
    draw_grid(4, 8)
    
    # World axes
    draw_axes(1.5)
    
    # === BASE (pan platform) ===
    glPushMatrix()
    
    # Apply base IMU rotation
    base_mat = quat_to_matrix(base_quat)
    glMultMatrixf(base_mat)
    
    # Base platform
    draw_box(1.5, 0.2, 1.5, COLOR_BASE)
    
    # Pivot column
    glTranslatef(0, 0.3, 0)
    draw_cylinder(0.15, 0.4, 12, (0.4, 0.4, 0.4))
    
    # === PAYLOAD (tilt head with Gregorian dish) ===
    glTranslatef(0, 0.4, 0)
    
    # Apply payload IMU rotation (relative to base)
    glPushMatrix()
    
    # Invert base rotation
    bw, bx, by, bz = base_quat
    inv_base = [bw, -bx, -by, -bz]  # Conjugate = inverse for unit quaternion
    inv_mat = quat_to_matrix(inv_base)
    glMultMatrixf(inv_mat)
    
    # Apply payload rotation (world frame)
    payload_mat = quat_to_matrix(payload_quat)
    glMultMatrixf(payload_mat)
    
    # Payload mounting bracket
    draw_box(0.5, 0.15, 0.3, COLOR_PAYLOAD)
    
    # Rotate dish to point along Z+ axis (forward)
    glTranslatef(0, 0.15, 0)
    glRotatef(90, 1, 0, 0)  # Tilt dish to face forward
    
    # Gregorian satellite dish!
    draw_gregorian_dish(scale=1.2)
    
    # Payload local axes (at dish center)
    glTranslatef(0, 0, 0.7)
    draw_axes(0.4)
    
    glPopMatrix()
    glPopMatrix()


def quat_to_euler(q):
    """Convert quaternion to Euler angles (roll, pitch, yaw) in degrees"""
    w, x, y, z = q
    
    # Roll
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)
    
    # Yaw
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def render_text(screen, font, imu_data):
    """Render HUD text overlay"""
    base_q, payload_q = imu_data.get()
    base_euler = quat_to_euler(base_q)
    payload_euler = quat_to_euler(payload_q)
    
    lines = [
        f"Dual BNO08x Gimbal Visualization",
        f"",
        f"Status: {'Connected' if imu_data.connected else 'Disconnected'}  Rate: {imu_data.rate_hz} Hz",
        f"",
        f"BASE (Blue):",
        f"  Roll: {base_euler[0]:+7.1f}°  Pitch: {base_euler[1]:+7.1f}°  Yaw: {base_euler[2]:+7.1f}°",
        f"",
        f"PAYLOAD (Red):",
        f"  Roll: {payload_euler[0]:+7.1f}°  Pitch: {payload_euler[1]:+7.1f}°  Yaw: {payload_euler[2]:+7.1f}°",
        f"",
        f"Controls: Arrow keys = rotate view, +/- = zoom, R = reset, Q = quit",
    ]
    
    y = 10
    for line in lines:
        if line:
            text_surface = font.render(line, True, (255, 255, 255))
            screen.blit(text_surface, (10, y))
        y += 20


def main():
    parser = argparse.ArgumentParser(description='3D Gimbal Visualization')
    parser.add_argument('--port', default='/dev/ttyACM1', help='Serial port')
    args = parser.parse_args()
    
    # Initialize pygame
    pygame.init()
    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT), DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Dual IMU Pan-Tilt Gimbal")
    font = pygame.font.SysFont('monospace', 16)
    
    # OpenGL setup
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)
    glEnable(GL_LIGHT0)
    glEnable(GL_COLOR_MATERIAL)
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
    
    glLightfv(GL_LIGHT0, GL_POSITION, (5, 10, 5, 1))
    glLightfv(GL_LIGHT0, GL_AMBIENT, (0.3, 0.3, 0.3, 1))
    glLightfv(GL_LIGHT0, GL_DIFFUSE, (0.7, 0.7, 0.7, 1))
    
    # Camera
    cam_distance = 5.0
    cam_rot_x = 30.0
    cam_rot_y = -45.0
    
    # IMU data
    imu_data = IMUData()
    stop_event = threading.Event()
    
    # Start serial reader thread
    reader_thread = threading.Thread(
        target=serial_reader, 
        args=(args.port, imu_data, stop_event),
        daemon=True
    )
    reader_thread.start()
    
    clock = pygame.time.Clock()
    running = True
    
    while running:
        for event in pygame.event.get():
            if event.type == QUIT:
                running = False
            elif event.type == KEYDOWN:
                if event.key == K_ESCAPE or event.key == K_q:
                    running = False
                elif event.key == K_r:
                    cam_distance = 5.0
                    cam_rot_x = 30.0
                    cam_rot_y = -45.0
                elif event.key == K_EQUALS or event.key == K_PLUS:
                    cam_distance = max(2, cam_distance - 0.5)
                elif event.key == K_MINUS:
                    cam_distance = min(15, cam_distance + 0.5)
        
        # Keyboard camera control
        keys = pygame.key.get_pressed()
        if keys[K_LEFT]:
            cam_rot_y -= 2
        if keys[K_RIGHT]:
            cam_rot_y += 2
        if keys[K_UP]:
            cam_rot_x = min(89, cam_rot_x + 2)
        if keys[K_DOWN]:
            cam_rot_x = max(-89, cam_rot_x - 2)
        
        # Clear
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glClearColor(0.15, 0.15, 0.2, 1.0)
        
        # Setup 3D projection
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(45, WINDOW_WIDTH / WINDOW_HEIGHT, 0.1, 100)
        
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        
        # Camera position
        cam_x = cam_distance * math.cos(math.radians(cam_rot_x)) * math.sin(math.radians(cam_rot_y))
        cam_y = cam_distance * math.sin(math.radians(cam_rot_x))
        cam_z = cam_distance * math.cos(math.radians(cam_rot_x)) * math.cos(math.radians(cam_rot_y))
        gluLookAt(cam_x, cam_y, cam_z, 0, 0.5, 0, 0, 1, 0)
        
        # Draw gimbal
        base_q, payload_q = imu_data.get()
        draw_gimbal(base_q, payload_q)
        
        # Draw HUD (2D overlay)
        glDisable(GL_DEPTH_TEST)
        glDisable(GL_LIGHTING)
        
        glMatrixMode(GL_PROJECTION)
        glPushMatrix()
        glLoadIdentity()
        glOrtho(0, WINDOW_WIDTH, WINDOW_HEIGHT, 0, -1, 1)
        
        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        glLoadIdentity()
        
        # Render text to pygame surface, then blit
        # (OpenGL text is complex, use pygame overlay)
        pygame.display.flip()
        
        # Render HUD on pygame surface
        surf = pygame.Surface((400, 250), pygame.SRCALPHA)
        surf.fill((0, 0, 0, 180))
        
        base_q, payload_q = imu_data.get()
        base_euler = quat_to_euler(base_q)
        payload_euler = quat_to_euler(payload_q)
        
        lines = [
            "Dual BNO08x Gimbal",
            "",
            f"{'Connected' if imu_data.connected else 'Disconnected'}  {imu_data.rate_hz} Hz",
            "",
            "BASE (Blue):",
            f" R:{base_euler[0]:+6.1f} P:{base_euler[1]:+6.1f} Y:{base_euler[2]:+6.1f}",
            "",
            "PAYLOAD (Red):",
            f" R:{payload_euler[0]:+6.1f} P:{payload_euler[1]:+6.1f} Y:{payload_euler[2]:+6.1f}",
            "",
            "Arrows=rotate  +/-=zoom  R=reset  Q=quit",
        ]
        
        y = 10
        for line in lines:
            text = font.render(line, True, (255, 255, 255))
            surf.blit(text, (10, y))
            y += 20
        
        screen.blit(surf, (10, 10))
        
        glPopMatrix()
        glMatrixMode(GL_PROJECTION)
        glPopMatrix()
        glMatrixMode(GL_MODELVIEW)
        
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        
        pygame.display.flip()
        clock.tick(60)
    
    stop_event.set()
    pygame.quit()


if __name__ == '__main__':
    main()
