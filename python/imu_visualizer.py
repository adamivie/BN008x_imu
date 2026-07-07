"""
IMU 3D Visualizer - Real-time orientation display for GY-BN008x

Displays a 3D cube that rotates in real-time based on IMU orientation data.
The cube represents the physical orientation of the IMU sensor.
"""

import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLU import *
import numpy as np
import time
import sys
from typing import Tuple
import argparse

from imu_reader import IMUReader


class IMUVisualizer:
    """3D visualization of IMU orientation using OpenGL"""
    
    def __init__(self, width: int = 1280, height: int = 720, simulate: bool = False):
        """
        Initialize visualizer
        
        Args:
            width: Window width in pixels
            height: Window height in pixels
            simulate: If True, generate simulated IMU data (no hardware needed)
        """
        self.width = width
        self.height = height
        self.simulate = simulate
        
        # IMU data
        self.quaternion = (1.0, 0.0, 0.0, 0.0)  # w, x, y, z
        self.imu_reader = None
        
        # Simulation state
        self.sim_time = 0.0
        
        # Stats
        self.fps = 0
        self.last_fps_time = time.time()
        self.frame_count = 0
        
        # Initialize pygame and OpenGL
        self._init_display()
        self._init_opengl()
        
    def _init_display(self):
        """Initialize pygame display"""
        pygame.init()
        pygame.display.set_mode((self.width, self.height), DOUBLEBUF | OPENGL)
        pygame.display.set_caption('GY-BN008x IMU Visualizer')
        
        # Font for text overlay
        self.font = pygame.font.Font(None, 36)
        self.small_font = pygame.font.Font(None, 24)
        
    def _init_opengl(self):
        """Initialize OpenGL settings"""
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glEnable(GL_COLOR_MATERIAL)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
        
        # Set up lighting
        glLightfv(GL_LIGHT0, GL_POSITION, (5, 5, 5, 1))
        glLightfv(GL_LIGHT0, GL_AMBIENT, (0.2, 0.2, 0.2, 1))
        glLightfv(GL_LIGHT0, GL_DIFFUSE, (0.8, 0.8, 0.8, 1))
        
        # Set up perspective
        glMatrixMode(GL_PROJECTION)
        gluPerspective(45, (self.width / self.height), 0.1, 50.0)
        glMatrixMode(GL_MODELVIEW)
        glTranslatef(0.0, 0.0, -5)
        
    def quaternion_to_matrix(self, q: Tuple[float, float, float, float]) -> np.ndarray:
        """
        Convert quaternion to 4x4 rotation matrix
        
        Args:
            q: Quaternion (w, x, y, z)
            
        Returns:
            4x4 rotation matrix
        """
        w, x, y, z = q
        
        # Normalize
        norm = np.sqrt(w*w + x*x + y*y + z*z)
        if norm > 0:
            w, x, y, z = w/norm, x/norm, y/norm, z/norm
        
        # Build rotation matrix
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y),   0],
            [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x),   0],
            [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y), 0],
            [0,             0,             0,             1]
        ], dtype=np.float32)
        
    def draw_cube(self):
        """Draw a colored cube representing the IMU"""
        glBegin(GL_QUADS)
        
        # Front face (red)
        glColor3f(1.0, 0.0, 0.0)
        glVertex3f(-1, -1, 1)
        glVertex3f(1, -1, 1)
        glVertex3f(1, 1, 1)
        glVertex3f(-1, 1, 1)
        
        # Back face (green)
        glColor3f(0.0, 1.0, 0.0)
        glVertex3f(-1, -1, -1)
        glVertex3f(-1, 1, -1)
        glVertex3f(1, 1, -1)
        glVertex3f(1, -1, -1)
        
        # Top face (blue)
        glColor3f(0.0, 0.0, 1.0)
        glVertex3f(-1, 1, -1)
        glVertex3f(-1, 1, 1)
        glVertex3f(1, 1, 1)
        glVertex3f(1, 1, -1)
        
        # Bottom face (yellow)
        glColor3f(1.0, 1.0, 0.0)
        glVertex3f(-1, -1, -1)
        glVertex3f(1, -1, -1)
        glVertex3f(1, -1, 1)
        glVertex3f(-1, -1, 1)
        
        # Right face (magenta)
        glColor3f(1.0, 0.0, 1.0)
        glVertex3f(1, -1, -1)
        glVertex3f(1, 1, -1)
        glVertex3f(1, 1, 1)
        glVertex3f(1, -1, 1)
        
        # Left face (cyan)
        glColor3f(0.0, 1.0, 1.0)
        glVertex3f(-1, -1, -1)
        glVertex3f(-1, -1, 1)
        glVertex3f(-1, 1, 1)
        glVertex3f(-1, 1, -1)
        
        glEnd()
        
    def draw_axes(self):
        """Draw coordinate axes (X=red, Y=green, Z=blue)"""
        glDisable(GL_LIGHTING)
        glBegin(GL_LINES)
        
        # X axis (red)
        glColor3f(1, 0, 0)
        glVertex3f(0, 0, 0)
        glVertex3f(2, 0, 0)
        
        # Y axis (green)
        glColor3f(0, 1, 0)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 2, 0)
        
        # Z axis (blue)
        glColor3f(0, 0, 1)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 0, 2)
        
        glEnd()
        glEnable(GL_LIGHTING)
        
    def draw_text_overlay(self):
        """Draw text overlay with IMU data"""
        # Switch to 2D rendering
        glMatrixMode(GL_PROJECTION)
        glPushMatrix()
        glLoadIdentity()
        glOrtho(0, self.width, 0, self.height, -1, 1)
        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        glLoadIdentity()
        
        glDisable(GL_DEPTH_TEST)
        glDisable(GL_LIGHTING)
        
        # Render text to surface
        w, x, y, z = self.quaternion
        
        texts = [
            f"GY-BN008x IMU Visualizer",
            f"Quaternion: w={w:+.3f} x={x:+.3f} y={y:+.3f} z={z:+.3f}",
            f"FPS: {self.fps:.1f}",
        ]
        
        if self.simulate:
            texts.append("Mode: SIMULATION (no hardware)")
        else:
            if self.imu_reader:
                stats = self.imu_reader.get_stats()
                texts.append(f"Packets: {stats['packets']}  Errors: {stats['errors']}")
                if stats['data_age'] > 1.0:
                    texts.append(f"WARNING: No data for {stats['data_age']:.1f}s")
        
        # Render each line
        y_pos = self.height - 40
        for text in texts:
            text_surface = self.small_font.render(text, True, (255, 255, 255))
            text_data = pygame.image.tostring(text_surface, "RGBA", True)
            
            glRasterPos2f(10, y_pos)
            glDrawPixels(text_surface.get_width(), text_surface.get_height(),
                        GL_RGBA, GL_UNSIGNED_BYTE, text_data)
            y_pos -= 30
        
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        
        # Restore 3D rendering
        glPopMatrix()
        glMatrixMode(GL_PROJECTION)
        glPopMatrix()
        glMatrixMode(GL_MODELVIEW)
        
    def update_simulation(self, dt: float):
        """Generate simulated IMU data"""
        self.sim_time += dt
        
        # Slow rotation around Z axis, small wobble on X/Y
        angle_z = self.sim_time * 0.5
        wobble = np.sin(self.sim_time * 2.0) * 0.1
        
        # Create quaternion from euler angles
        cy = np.cos(angle_z * 0.5)
        sy = np.sin(angle_z * 0.5)
        cx = np.cos(wobble * 0.5)
        sx = np.sin(wobble * 0.5)
        
        # Simplified quaternion multiplication (Z * X rotation)
        w = cy * cx
        x = cy * sx
        y = sy * cx
        z = sy * sx
        
        self.quaternion = (w, x, y, z)
        
    def update_from_imu(self, quaternion: Tuple[float, float, float, float]):
        """Callback for real IMU data"""
        self.quaternion = quaternion
        
    def render(self):
        """Render one frame"""
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        
        # Save current transform
        glPushMatrix()
        
        # Apply IMU rotation
        rotation_matrix = self.quaternion_to_matrix(self.quaternion)
        glMultMatrixf(rotation_matrix.T)  # OpenGL uses column-major
        
        # Draw 3D objects
        self.draw_axes()
        self.draw_cube()
        
        # Restore transform
        glPopMatrix()
        
        # Draw 2D overlay
        self.draw_text_overlay()
        
        pygame.display.flip()
        
        # Update FPS counter
        self.frame_count += 1
        current_time = time.time()
        if current_time - self.last_fps_time >= 1.0:
            self.fps = self.frame_count / (current_time - self.last_fps_time)
            self.frame_count = 0
            self.last_fps_time = current_time
            
    def run(self):
        """Main application loop"""
        # Start IMU reader if not simulating
        if not self.simulate:
            self.imu_reader = IMUReader()
            if not self.imu_reader.start(callback=self.update_from_imu):
                print("Failed to connect to IMU. Running in simulation mode.")
                self.simulate = True
        
        print("\n" + "="*60)
        print("GY-BN008x IMU 3D Visualizer")
        print("="*60)
        if self.simulate:
            print("Mode: SIMULATION (no hardware required)")
        else:
            print(f"Mode: LIVE DATA from {self.imu_reader.port}")
        print("\nControls:")
        print("  ESC or Q - Quit")
        print("  S - Toggle simulation mode")
        print("="*60 + "\n")
        
        clock = pygame.time.Clock()
        running = True
        last_time = time.time()
        
        try:
            while running:
                # Handle events
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.KEYDOWN:
                        if event.key == pygame.K_ESCAPE or event.key == pygame.K_q:
                            running = False
                        elif event.key == pygame.K_s:
                            self.simulate = not self.simulate
                            print(f"Simulation mode: {'ON' if self.simulate else 'OFF'}")
                
                # Update
                current_time = time.time()
                dt = current_time - last_time
                last_time = current_time
                
                if self.simulate:
                    self.update_simulation(dt)
                
                # Render
                self.render()
                
                # Maintain frame rate
                clock.tick(60)  # 60 FPS
                
        except KeyboardInterrupt:
            print("\nInterrupted by user")
        finally:
            self.cleanup()
            
    def cleanup(self):
        """Clean up resources"""
        if self.imu_reader:
            self.imu_reader.stop()
        pygame.quit()
        print("Visualizer stopped")


def main():
    parser = argparse.ArgumentParser(description='GY-BN008x IMU 3D Visualizer')
    parser.add_argument('--simulate', action='store_true',
                       help='Run in simulation mode (no hardware required)')
    parser.add_argument('--port', type=str, default=None,
                       help='Serial port for IMU (auto-detect if not specified)')
    parser.add_argument('--width', type=int, default=1280,
                       help='Window width (default: 1280)')
    parser.add_argument('--height', type=int, default=720,
                       help='Window height (default: 720)')
    
    args = parser.parse_args()
    
    visualizer = IMUVisualizer(
        width=args.width,
        height=args.height,
        simulate=args.simulate
    )
    
    visualizer.run()


if __name__ == '__main__':
    main()
