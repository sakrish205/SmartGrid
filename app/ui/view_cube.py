"""Seamless Qt viewport panel; camera navigation only."""
from PySide6.QtCore import Qt, QPointF, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget, QToolButton, QSizePolicy
from app.ui.view_cube_geometry import orientation, tiles, home_target


class ViewCube(QWidget):
    def __init__(self, viewer):
        super().__init__(viewer)
        self.viewer = viewer
        self.setFixedWidth(148)
        self.setMinimumHeight(196)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(True)
        self.setToolTip('View only: faces, edges, corners or drag to orbit')
        self._polygons = []
        self._hover = None
        self._press = self._last = None
        self._dragged = False
        self._signature = None
        self._background = None
        self._selection_signature = None
        self._home_button = QToolButton(self)
        self._home_button.setText('Home')
        self._home_button.setToolTip('Restore isometric view')
        self._home_button.setAccessibleName('Home isometric view')
        self._home_button.setGeometry(49, 130, 50, 20)
        self._home_button.clicked.connect(self._home)
        self._timer = QTimer(self); self._timer.setInterval(100)
        self._timer.timeout.connect(self._sync)
        self.hide()

    def activate(self):
        self.setEnabled(not self.viewer._select_mode)
        self.show(); self._sync()

    def showEvent(self, event):
        super().showEvent(event); self._timer.start()

    def hideEvent(self, event):
        self._timer.stop(); super().hideEvent(event)

    def _up_axis(self):
        data = self.viewer._mesh_data
        return data.up_axis if data is not None else 2

    def _sync(self):
        if not self.isVisible():
            return
        background = QColor(self.viewer._colors['background'])
        if background != self._background:
            self._background = background
            foreground = '#e2e8f0' if background.lightness() < 128 else '#46515c'
            self._home_button.setStyleSheet(
                'QToolButton{background:transparent;border:0;color:' + foreground +
                ';font-size:11px;padding:2px;} QToolButton:hover{background:rgba(100,150,200,45);border-radius:3px;}'
            )
            self.update()
        camera = self.viewer.plotter.camera
        direction = tuple(-x for x in camera.GetDirectionOfProjection())
        up = tuple(camera.GetViewUp())
        selection = tuple(sorted(self.viewer._cube_regions.items()))
        if selection != self._selection_signature:
            self._selection_signature = selection
            self.update()
        signature = direction + up + (self._up_axis(),)
        if signature != self._signature:
            self._signature = signature
            self._polygons = [(target, QPolygonF([QPointF(74+35*x, 64-35*y) for x,y in pts]), label, shade, region)
                              for target, pts, label, shade, region in tiles(direction, up, self._up_axis(), True)]
            self.update()

    def paintEvent(self, event):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor(self.viewer._colors['background']))
        p.setFont(QFont('Segoe UI', 8, QFont.Weight.DemiBold))
        for target, poly, label, shade, region in self._polygons:
            value = int(179+52*shade)
            selected = self.viewer._cube_regions.get(region)
            color = QColor(value, min(255,value+4), min(255,value+8))
            if selected is not None:
                color = QColor(self.viewer._colors['face_highlight_negative' if selected else 'face_highlight'])
            if self._hover == target:
                color = color.lighter(115) if selected is not None else QColor('#a6c9e7')
            p.setBrush(color)
            p.setPen(QPen(QColor('#87939f'), .65)); p.drawPolygon(poly)
            if label:
                p.setPen(QColor('#ffffff' if color.lightness() < 115 else '#24354a'))
                p.drawText(poly.boundingRect(), Qt.AlignmentFlag.AlignCenter, label)
        p.setFont(QFont('Segoe UI', 8))
        p.setPen(QColor('#e2e8f0' if QColor(self.viewer._colors['background']).lightness() < 128 else '#46515c'))
        from PySide6.QtCore import QRect
        for negative, title in ((False, 'Selected'), (True, 'Excluded')):
            names = [name for name, flag in sorted(self.viewer._cube_regions.items()) if flag == negative]
            if names:
                p.drawText(QRect(4, 151 if not negative else 173, 140, 23),
                           Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap,
                           title + ': ' + ', '.join(names))
        p.end()

    def _target(self, point):
        for target, poly, _, _, _ in reversed(self._polygons):
            if poly.containsPoint(point, Qt.FillRule.OddEvenFill):
                return target
        return None

    def _align(self, target):
        if self.viewer._select_mode:
            return
        d, up = orientation(target, self._up_axis())
        # Preserve focal point and camera distance/zoom; only change orientation.
        cam = self.viewer.plotter.camera
        focal = cam.GetFocalPoint(); distance = cam.GetDistance()
        cam.SetPosition(*(focal[i]+distance*float(d[i]) for i in range(3)))
        cam.SetViewUp(*up); cam.OrthogonalizeViewUp()
        self.viewer.plotter.renderer.ResetCameraClippingRange()
        self.viewer.plotter.render(); self._sync()

    def _home(self):
        self._align(home_target(self._up_axis()))

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and not self.viewer._select_mode:
            self._press = self._last = event.position(); self._dragged = False
        event.accept()

    def mouseMoveEvent(self, event):
        pos = event.position()
        if self._press is not None and not self.viewer._select_mode:
            if (pos-self._press).manhattanLength() > 4:
                self._dragged = True
            if self._dragged:
                delta = pos-self._last; cam = self.viewer.plotter.camera
                cam.Azimuth(-delta.x()*.6); cam.Elevation(delta.y()*.6)
                cam.OrthogonalizeViewUp()
                self.viewer.plotter.renderer.ResetCameraClippingRange()
                self.viewer.plotter.render(); self._sync()
            self._last = pos
        hover = self._target(pos)
        if hover != self._hover:
            self._hover = hover; self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        if self._press is not None and not self._dragged and event.button() == Qt.MouseButton.LeftButton:
            target = self._target(event.position())
            if target is not None:
                self._align(target)
        self._press = self._last = None; self._dragged = False
        event.accept()

    def leaveEvent(self, event):
        self._hover = None; self.update(); super().leaveEvent(event)
