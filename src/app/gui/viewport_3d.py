"""
3D Viewport Widget using OpenGL
"""

import logging
import math
from typing import Optional

from PyQt6.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QCheckBox
from PyQt6.QtOpenGLWidgets import QOpenGLWidget
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QMouseEvent, QWheelEvent

try:
    from OpenGL.GL import *
    from OpenGL.GLU import *
    OPENGL_AVAILABLE = True
except ImportError:
    OPENGL_AVAILABLE = False

logger = logging.getLogger(__name__)


class Viewport3DWidget(QWidget):
    """Container widget for 3D viewport with controls."""

    def __init__(self):
        super().__init__()
        self._setup_ui()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # OpenGL widget
        if OPENGL_AVAILABLE:
            self.gl_widget = OpenGLViewport()
            layout.addWidget(self.gl_widget, stretch=1)
        else:
            from PyQt6.QtWidgets import QLabel
            label = QLabel("OpenGL not available.\nInstall PyOpenGL to enable 3D view.")
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            layout.addWidget(label, stretch=1)
            self.gl_widget = None

        # View controls
        controls_layout = QHBoxLayout()

        self.show_tool_check = QCheckBox("Tool")
        self.show_tool_check.setChecked(True)
        self.show_tool_check.stateChanged.connect(self._on_display_changed)
        controls_layout.addWidget(self.show_tool_check)

        self.show_wheel_check = QCheckBox("Wheel")
        self.show_wheel_check.setChecked(True)
        self.show_wheel_check.stateChanged.connect(self._on_display_changed)
        controls_layout.addWidget(self.show_wheel_check)

        self.show_path_check = QCheckBox("Path")
        self.show_path_check.setChecked(True)
        self.show_path_check.stateChanged.connect(self._on_display_changed)
        controls_layout.addWidget(self.show_path_check)

        controls_layout.addStretch()

        from PyQt6.QtWidgets import QPushButton
        reset_btn = QPushButton("Reset View")
        reset_btn.clicked.connect(self._on_reset_view)
        controls_layout.addWidget(reset_btn)

        layout.addLayout(controls_layout)

    def _on_display_changed(self):
        """Handle display option change."""
        if self.gl_widget:
            self.gl_widget.show_tool = self.show_tool_check.isChecked()
            self.gl_widget.show_wheel = self.show_wheel_check.isChecked()
            self.gl_widget.show_path = self.show_path_check.isChecked()
            self.gl_widget.update()

    def _on_reset_view(self):
        """Reset the view to default."""
        if self.gl_widget:
            self.gl_widget.reset_view()

    def set_tool_params(self, params: dict):
        """Set tool parameters for visualization."""
        if self.gl_widget:
            self.gl_widget.tool_params = params
            self.gl_widget.update()

    def set_toolpath(self, path: list):
        """Set toolpath for visualization."""
        if self.gl_widget:
            self.gl_widget.toolpath = path
            self.gl_widget.update()


class OpenGLViewport(QOpenGLWidget):
    """OpenGL viewport for 3D rendering."""

    def __init__(self):
        super().__init__()

        # View parameters
        self.rotation_x = 30.0
        self.rotation_y = 45.0
        self.zoom = 1.0
        self.pan_x = 0.0
        self.pan_y = 0.0

        # Mouse tracking
        self.last_mouse_pos = None
        self.setMouseTracking(True)

        # Display options
        self.show_tool = True
        self.show_wheel = True
        self.show_path = True

        # Data
        self.tool_params: Optional[dict] = None
        self.wheel_params: Optional[dict] = None
        self.toolpath: list = []

    def reset_view(self):
        """Reset view to default."""
        self.rotation_x = 30.0
        self.rotation_y = 45.0
        self.zoom = 1.0
        self.pan_x = 0.0
        self.pan_y = 0.0
        self.update()

    def initializeGL(self):
        """Initialize OpenGL."""
        glClearColor(0.15, 0.15, 0.15, 1.0)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glEnable(GL_COLOR_MATERIAL)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)

        # Light position
        glLightfv(GL_LIGHT0, GL_POSITION, [1.0, 1.0, 1.0, 0.0])
        glLightfv(GL_LIGHT0, GL_AMBIENT, [0.3, 0.3, 0.3, 1.0])
        glLightfv(GL_LIGHT0, GL_DIFFUSE, [0.8, 0.8, 0.8, 1.0])

    def resizeGL(self, width: int, height: int):
        """Handle resize."""
        glViewport(0, 0, width, height)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()

        aspect = width / height if height > 0 else 1.0
        gluPerspective(45.0, aspect, 0.1, 1000.0)

        glMatrixMode(GL_MODELVIEW)

    def paintGL(self):
        """Render the scene."""
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glLoadIdentity()

        # Camera setup
        glTranslatef(self.pan_x, self.pan_y, -100.0 / self.zoom)
        glRotatef(self.rotation_x, 1.0, 0.0, 0.0)
        glRotatef(self.rotation_y, 0.0, 1.0, 0.0)

        # Draw coordinate axes
        self._draw_axes()

        # Draw grid
        self._draw_grid()

        # Draw tool
        if self.show_tool:
            self._draw_tool()

        # Draw wheel
        if self.show_wheel:
            self._draw_wheel()

        # Draw toolpath
        if self.show_path and self.toolpath:
            self._draw_toolpath()

    def _draw_axes(self):
        """Draw coordinate axes."""
        glDisable(GL_LIGHTING)
        glLineWidth(2.0)

        glBegin(GL_LINES)
        # X axis - Red
        glColor3f(1.0, 0.0, 0.0)
        glVertex3f(0, 0, 0)
        glVertex3f(20, 0, 0)

        # Y axis - Green
        glColor3f(0.0, 1.0, 0.0)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 20, 0)

        # Z axis - Blue
        glColor3f(0.0, 0.0, 1.0)
        glVertex3f(0, 0, 0)
        glVertex3f(0, 0, 20)
        glEnd()

        glEnable(GL_LIGHTING)

    def _draw_grid(self):
        """Draw ground grid."""
        glDisable(GL_LIGHTING)
        glColor3f(0.3, 0.3, 0.3)
        glLineWidth(1.0)

        glBegin(GL_LINES)
        for i in range(-50, 51, 10):
            glVertex3f(i, -50, 0)
            glVertex3f(i, 50, 0)
            glVertex3f(-50, i, 0)
            glVertex3f(50, i, 0)
        glEnd()

        glEnable(GL_LIGHTING)

    def _draw_tool(self):
        """Draw the end mill tool."""
        glColor3f(0.7, 0.7, 0.8)

        # Simple cylinder representation
        diameter = 10.0
        if self.tool_params:
            diameter = self.tool_params.get("diameter", 10.0)

        radius = diameter / 2.0

        # Draw cylinder using quadric
        quadric = gluNewQuadric()
        gluQuadricNormals(quadric, GLU_SMOOTH)

        glPushMatrix()
        glRotatef(-90, 1, 0, 0)  # Align with Z axis
        gluCylinder(quadric, radius, radius, 50.0, 32, 1)

        # End cap
        glTranslatef(0, 0, 0)
        gluDisk(quadric, 0, radius, 32, 1)
        glPopMatrix()

        gluDeleteQuadric(quadric)

    def _draw_wheel(self):
        """Draw the grinding wheel."""
        glColor3f(0.4, 0.4, 0.5)

        radius = 62.5  # Default 125mm diameter
        width = 15.0

        if self.wheel_params:
            radius = self.wheel_params.get("diameter", 125.0) / 2.0
            width = self.wheel_params.get("width", 15.0)

        quadric = gluNewQuadric()
        gluQuadricNormals(quadric, GLU_SMOOTH)

        glPushMatrix()
        glTranslatef(50, 0, 30)  # Position wheel
        glRotatef(90, 0, 1, 0)

        # Draw wheel as torus-like shape
        gluCylinder(quadric, radius, radius, width, 64, 1)

        # End caps
        gluDisk(quadric, 0, radius, 64, 1)
        glTranslatef(0, 0, width)
        gluDisk(quadric, 0, radius, 64, 1)

        glPopMatrix()
        gluDeleteQuadric(quadric)

    def _draw_toolpath(self):
        """Draw the toolpath."""
        glDisable(GL_LIGHTING)
        glLineWidth(2.0)

        glBegin(GL_LINE_STRIP)
        for point in self.toolpath:
            if hasattr(point, 'is_rapid') and point.is_rapid:
                glColor3f(1.0, 1.0, 0.0)  # Yellow for rapid
            else:
                glColor3f(0.0, 1.0, 0.0)  # Green for feed

            if hasattr(point, 'x'):
                glVertex3f(point.x, point.y, point.z)
            elif isinstance(point, (list, tuple)):
                glVertex3f(point[0], point[1], point[2])
        glEnd()

        glEnable(GL_LIGHTING)

    def mousePressEvent(self, event: QMouseEvent):
        """Handle mouse press."""
        self.last_mouse_pos = event.position()

    def mouseMoveEvent(self, event: QMouseEvent):
        """Handle mouse move."""
        if self.last_mouse_pos is None:
            return

        pos = event.position()
        dx = pos.x() - self.last_mouse_pos.x()
        dy = pos.y() - self.last_mouse_pos.y()

        if event.buttons() & Qt.MouseButton.LeftButton:
            # Rotate view
            self.rotation_y += dx * 0.5
            self.rotation_x += dy * 0.5
            self.update()
        elif event.buttons() & Qt.MouseButton.MiddleButton:
            # Pan view
            self.pan_x += dx * 0.1
            self.pan_y -= dy * 0.1
            self.update()

        self.last_mouse_pos = pos

    def mouseReleaseEvent(self, event: QMouseEvent):
        """Handle mouse release."""
        self.last_mouse_pos = None

    def wheelEvent(self, event: QWheelEvent):
        """Handle mouse wheel for zoom."""
        delta = event.angleDelta().y()
        if delta > 0:
            self.zoom *= 1.1
        else:
            self.zoom /= 1.1

        self.zoom = max(0.1, min(10.0, self.zoom))
        self.update()
