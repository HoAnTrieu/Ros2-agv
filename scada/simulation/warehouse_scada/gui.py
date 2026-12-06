"""Giao diện SCADA desktop PySide6: Dashboard, Warehouse Editor, Mecanum, AS/RS, Reports, Settings."""
from __future__ import annotations
from dataclasses import asdict
from datetime import datetime
import math
from pathlib import Path
import sys

from PySide6.QtCore import Qt, QTimer, Signal, QRectF, QPointF
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QBrush, QPolygonF, QShortcut, QKeySequence
from PySide6.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
    QFormLayout, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton, QScrollArea,
    QSizePolicy, QSlider, QSpinBox, QSplitter, QTabWidget, QTableWidget,
    QTableWidgetItem, QTextEdit, QVBoxLayout, QWidget
)

from .core import Simulation, RobotConfig, Warehouse, Pose, mecanum_inverse, mecanum_forward
from .reports import export_excel, export_html


COLORS = {
    "base": "#0b1220", "panel": "#121f30", "panel2": "#17283d", "stroke": "#294056",
    "text": "#e5eefb", "muted": "#93a9bf", "cyan": "#45cde0", "green": "#34d6b0",
    "amber": "#f3b65b", "red": "#f87171", "blue": "#5c9dff"
}

STYLE = """
QWidget { background: #0b1220; color: #e5eefb; font-family: 'Segoe UI', 'Noto Sans', Arial; font-size: 12px; }
QMainWindow, QTabWidget::pane { background: #0b1220; }
QFrame#Panel, QGroupBox { background: #121f30; border: 1px solid #273e55; border-radius: 12px; }
QGroupBox { margin-top: 13px; padding: 15px 10px 10px 10px; font-weight: bold; color: #b4e7f0; }
QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 0 8px; }
QTabBar::tab { padding: 13px 19px; margin-right: 4px; background: #112034; color: #a5bacd; border-top-left-radius: 8px; border-top-right-radius: 8px; font-weight: 600; }
QTabBar::tab:selected { background: #1d334a; color: #5cdeeb; border-bottom: 2px solid #45cde0; }
QTabWidget::pane { border-top: 1px solid #26394c; }
QPushButton { background: #213750; padding: 9px 14px; border: 1px solid #37536c; border-radius: 8px; font-weight: 600; }
QPushButton:hover { background: #2c4863; border-color: #4da7cb; }
QPushButton:pressed { background: #164867; }
QPushButton:checked { background: #146477; border: 1px solid #45cde0; color: white; }
QPushButton:disabled { background: #162335; color: #66798c; }
QPushButton#Primary { background: #007d93; color: #fff; border: 1px solid #13a9bc; }
QPushButton#Primary:hover { background: #089eb0; }
QPushButton#Danger { background: #54272f; color: #fecaca; border: 1px solid #904650; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox { background: #0e1b2a; border: 1px solid #34516b; border-radius: 7px; padding: 7px 9px; min-height: 19px; selection-background-color: #177b92; }
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus { border: 1px solid #45cde0; }
QComboBox::drop-down { border: none; width: 21px; }
QComboBox QAbstractItemView { background: #182b3f; color: white; selection-background-color: #145873; }
QTableWidget { background: #111e2d; border: 1px solid #2c4258; border-radius: 8px; gridline-color: #2c4258; alternate-background-color: #192a3b; selection-background-color: #15526a; }
QHeaderView::section { background: #20364c; color: #87cbd7; border: none; border-bottom: 1px solid #35516a; padding: 9px; font-weight: bold; }
QScrollBar:vertical { background: #112033; width: 11px; }
QScrollBar::handle:vertical { background: #39516c; border-radius: 5px; min-height: 30px; }
QScrollArea { border: none; background: transparent; }
QSlider::groove:horizontal { height: 6px; border-radius: 3px; background: #31506a; }
QSlider::handle:horizontal { background: #4bd6e4; width: 16px; margin: -6px 0; border-radius: 8px; }
QTextEdit { background: #0d1928; border: 1px solid #2b435a; border-radius: 8px; padding: 8px; color: #b3c8d9; }
QSplitter::handle { background: #0b1220; width: 8px; }
"""


def label(text: str, size: int = 12, color: str = "", bold: bool = False) -> QLabel:
    w = QLabel(text)
    w.setWordWrap(True)
    w.setFont(QFont("Segoe UI", size, QFont.Weight.Bold if bold else QFont.Weight.Normal))
    if color:
        w.setStyleSheet(f"color:{color}; background:transparent; border:none;")
    return w


def button(text: str, callback=None, primary: bool = False, danger: bool = False) -> QPushButton:
    b = QPushButton(text)
    if primary: b.setObjectName("Primary")
    if danger: b.setObjectName("Danger")
    if callback: b.clicked.connect(callback)
    return b


def panel(title: str = "") -> tuple[QFrame, QVBoxLayout]:
    f = QFrame(); f.setObjectName("Panel")
    lay = QVBoxLayout(f)
    lay.setContentsMargins(14, 13, 14, 13); lay.setSpacing(11)
    if title: lay.addWidget(label(title, 12, COLORS["cyan"], True))
    return f, lay


def card(title: str, val: str = "--", accent: str = "#4bd5e0") -> tuple[QFrame, QLabel]:
    f, lay = panel()
    lay.setSpacing(2)
    lay.addWidget(label(title.upper(), 9, COLORS["muted"], True))
    v = label(val, 21, accent, True); lay.addWidget(v)
    return f, v


class MapCanvas(QWidget):
    clicked = Signal(int, int)
    hovered = Signal(int, int)

    def __init__(self, sim: Simulation, parent=None):
        super().__init__(parent)
        self.sim = sim
        self.zoom = 1.0
        self.show_odom = True
        self.show_grid = True
        self.show_route = True
        self.selected: tuple[int, int] | None = None
        self.setMinimumSize(350, 295)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setMouseTracking(True)
        self.pan = QPointF(0, 0)
        self.drag_anchor = None
        self._transform = (0., 0., 1.)

    def _screen(self, r: int, c: int):
        ox, oy, px = self._transform
        return ox + c * px, oy + r * px

    def _world(self, x: float, y: float):
        wh = self.sim.wh
        ox, oy, px = self._transform
        return ox + x / wh.resolution * px, oy + (wh.rows - y / wh.resolution) * px

    def _cell_at(self, pos: QPointF) -> tuple[int, int] | None:
        ox, oy, px = self._transform
        if px <= 0:
            return None
        col = math.floor((pos.x() - ox) / px)
        row = math.floor((pos.y() - oy) / px)
        return (row, col) if self.sim.wh.inside(row, col) else None

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#0c1827"))
        wh = self.sim.wh
        px = min((self.width() - 30) / wh.cols, (self.height() - 38) / wh.rows) * self.zoom
        px = max(5.0, px)
        ox = (self.width() - wh.cols * px) / 2 + self.pan.x()
        oy = (self.height() - wh.rows * px) / 2 + self.pan.y()
        self._transform = ox, oy, px
        bg = QRectF(ox, oy, wh.cols * px, wh.rows * px)
        p.fillRect(bg, QColor("#13243a"))
        pen_grid = QPen(QColor("#263b51"), 0.65)
        for r in range(wh.rows):
            for c in range(wh.cols):
                cell = wh.cells[r][c]
                x, y = self._screen(r, c)
                rect = QRectF(x + 1.2, y + 1.2, px - 2.4, px - 2.4)
                if cell.kind == "rack":
                    fill = "#167d78" if cell.sku else "#24485a"
                    p.fillRect(rect, QColor(fill))
                    p.setPen(QPen(QColor("#48d8ca") if cell.sku else QColor("#558499"), 1.1))
                    p.drawRoundedRect(rect, 2, 2)
                    p.setPen(QColor("#e1fffa") if cell.sku else QColor("#b4d2dd"))
                    if px >= 17:
                        p.setFont(QFont("Segoe UI", max(7, min(10, int(px * .28))), QFont.Weight.Bold))
                        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, f"{r+1},{c+1}" if not cell.sku else "▣")
                    if cell.reserved_by:
                        p.setPen(QPen(QColor("#ffc86a"), 2, Qt.PenStyle.DashLine))
                        p.drawRect(rect.adjusted(1, 1, -1, -1))
                elif cell.kind == "obstacle":
                    p.fillRect(rect, QColor("#823e52"))
                    p.setPen(QPen(QColor("#e18da0"), 1))
                    p.drawRect(rect)
                    p.drawLine(QPointF(x+px*.22,y+px*.22), QPointF(x+px*.78,y+px*.78))
                    p.drawLine(QPointF(x+px*.78,y+px*.22), QPointF(x+px*.22,y+px*.78))
                elif cell.kind in ("inbound", "outbound", "home"):
                    cols = {"inbound": ("#715117", "#f8c96b", "IN"), "outbound": ("#4f327f", "#d2adff", "OUT"), "home": ("#174b80", "#69b9ff", "H")}
                    fill, stroke, tag = cols[cell.kind]
                    p.fillRect(rect, QColor(fill))
                    p.setPen(QPen(QColor(stroke), 1.5)); p.drawRoundedRect(rect, 4, 4)
                    p.setFont(QFont("Segoe UI", max(7, min(11, int(px*.32))), QFont.Weight.Bold))
                    p.drawText(rect, Qt.AlignmentFlag.AlignCenter, tag)
                if self.show_grid:
                    p.setPen(pen_grid)
                    p.drawRect(QRectF(x, y, px, px))
        if self.selected is not None and wh.inside(*self.selected):
            sr, sc = self.selected; sx, sy = self._screen(sr, sc)
            p.setPen(QPen(QColor("#ffe68a"), 2.2)); p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawRect(QRectF(sx+1, sy+1, px-2, px-2))
        if self.show_route and self.sim.route:
            pts = [QPointF(*self._world(*wh.center(rc))) for rc in self.sim.route]
            pathpen = QPen(QColor("#64d6ff"), 2.6, Qt.PenStyle.DashLine)
            p.setPen(pathpen)
            for a, b in zip(pts, pts[1:]): p.drawLine(a, b)
            for pt in pts: p.setBrush(QColor("#80deea")); p.setPen(Qt.PenStyle.NoPen); p.drawEllipse(pt, 2.8, 2.8)
        def trail(hist, color, width=1.8):
            if len(hist) > 1:
                p.setPen(QPen(QColor(color), width))
                pts = [QPointF(*self._world(*v)) for v in hist[::max(1, len(hist)//700)]]
                for a, b in zip(pts, pts[1:]): p.drawLine(a,b)
        trail(self.sim.route_history, "#3ab48c")
        if self.show_odom: trail(self.sim.odom_history, "#e8b36d", 1.3)
        pose = self.sim.pose
        x, y = self._world(pose.x, pose.y)
        scale = px / wh.resolution
        length = self.sim.cfg.body_length * scale
        width = self.sim.cfg.body_width * scale
        p.save(); p.translate(x, y); p.rotate(-math.degrees(pose.yaw))
        body = QRectF(-length/2, -width/2, length, width)
        p.setBrush(QColor("#296fd5")); p.setPen(QPen(QColor("#b9d9ff"), 1.6))
        p.drawRoundedRect(body, 5, 5)
        for xx in (-length*.33,length*.33):
            for yy in (-width*.52,width*.52):
                p.setBrush(QColor("#e2ecfc")); p.setPen(Qt.PenStyle.NoPen)
                p.drawRoundedRect(QRectF(xx-length*.13, yy-width*.07, length*.26, width*.14), 2, 2)
        arrow = QPolygonF([QPointF(length*.32,0), QPointF(length*.06,-width*.22), QPointF(length*.06,width*.22)])
        p.setBrush(QColor("#eaffff")); p.drawPolygon(arrow)
        p.restore()
        if self.show_odom:
            xo, yo = self._world(self.sim.odom.x, self.sim.odom.y)
            p.setPen(QPen(QColor("#f0b96c"), 2)); p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QPointF(xo, yo), 5, 5)
            p.drawLine(QPointF(xo-7,yo), QPointF(xo+7,yo))
            p.drawLine(QPointF(xo,yo-7), QPointF(xo,yo+7))
        p.setPen(QColor("#7fa3c0")); p.setFont(QFont("Segoe UI", 9))
        p.drawText(10, 17, f"MAP  {wh.cols*wh.resolution:.2f} × {wh.rows*wh.resolution:.2f} m   |   {wh.resolution:.2f} m/ô   |   zoom {self.zoom:.1f}×")
        p.end()

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.MiddleButton:
            self.drag_anchor = event.position(); return
        if event.button() == Qt.MouseButton.LeftButton:
            rc = self._cell_at(event.position())
            if rc:
                self.selected = rc
                self.clicked.emit(*rc)
                self.update()
            self.setFocus()

    def mouseMoveEvent(self, event):
        if self.drag_anchor is not None:
            self.pan += event.position() - self.drag_anchor
            self.drag_anchor = event.position(); self.update(); return
        rc = self._cell_at(event.position())
        if rc: self.hovered.emit(*rc)

    def mouseReleaseEvent(self, event):
        self.drag_anchor = None

    def wheelEvent(self, event):
        self.zoom = max(.6, min(3.5, self.zoom * (1.15 if event.angleDelta().y() > 0 else 1/1.15)))
        self.update()

    def keyPressEvent(self, event):
        if event.isAutoRepeat(): return
        mapping = {Qt.Key.Key_W: (1,0,0), Qt.Key.Key_S: (-1,0,0),
                   Qt.Key.Key_A: (0,1,0), Qt.Key.Key_D: (0,-1,0),
                   Qt.Key.Key_Q: (0,0,1), Qt.Key.Key_E: (0,0,-1)}
        if event.key() in mapping and not self.sim.active:
            sx, sy, sz = mapping[event.key()]
            self.sim.manual = (sx*self.sim.cfg.vx_max, sy*self.sim.cfg.vy_max, sz*self.sim.cfg.wz_max)
            self.sim.mode = "IDLE"
        else: super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.key() in (Qt.Key.Key_W, Qt.Key.Key_A, Qt.Key.Key_S, Qt.Key.Key_D, Qt.Key.Key_Q, Qt.Key.Key_E):
            if not event.isAutoRepeat(): self.sim.manual = (0,0,0)
        else: super().keyReleaseEvent(event)


class ArmWidget(QWidget):
    def __init__(self, sim: Simulation):
        super().__init__(); self.sim = sim
        self.setMinimumHeight(170)
    def paintEvent(self, event):
        p=QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(),QColor("#112033"))
        w,h=self.width(),self.height()
        p.setPen(QPen(QColor("#486b87"),4)); p.drawLine(25,35,w-25,35)
        p.drawLine(25,h-25,w-25,h-25)
        prog=self.sim.arm_progress
        # X-Y-Z: mô phỏng cơ cấu gantry chạy X, nâng hạ Z; vị trí Y biểu diễn theo nhãn.
        x=35+(w-70)*(prog if prog<=.5 else 1-prog)
        z=50+(h-105)*abs(math.sin(math.pi*prog))
        p.setPen(QPen(QColor("#45cde0"),3)); p.drawLine(QPointF(x,36),QPointF(x,z))
        p.setBrush(QColor("#45cde0")); p.setPen(Qt.PenStyle.NoPen); p.drawRoundedRect(QRectF(x-13,z-3,26,14),3,3)
        p.setBrush(QColor("#f2b959")); p.drawRoundedRect(QRectF(x-10,z+13,20,13),2,2)
        p.setPen(QColor("#dbeafb")); p.setFont(QFont("Segoe UI",10,QFont.Weight.Bold))
        name=self.sim.arm_action or "CHỜ TÁC VỤ"
        p.drawText(QRectF(5,5,w-10,23),Qt.AlignmentFlag.AlignCenter,name)
        p.setPen(QColor("#91b3ca")); p.setFont(QFont("Segoe UI",9))
        p.drawText(QRectF(5,h-23,w-10,20),Qt.AlignmentFlag.AlignCenter,f"X: {prog*100:4.0f}%   |   Y: {prog*80:4.0f}%   |   Z: {abs(math.sin(math.pi*prog))*100:4.0f}%")
        p.end()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.sim=Simulation()
        self.setWindowTitle("SMART WAREHOUSE SCADA  |  AS/RS + MECANUM")
        self.resize(1530, 920)
        self.setMinimumSize(1030, 680)
        self.tool="select"
        self.selected_rc: tuple[int,int] | None=None
        self.ui_counter=0
        self.statusBar().showMessage("SIMULATION MODE  •  OFFLINE  •  Ready")
        root=QWidget(); self.setCentralWidget(root)
        layout=QVBoxLayout(root); layout.setContentsMargins(16,12,16,12); layout.setSpacing(10)
        header=QHBoxLayout()
        title_block=QVBoxLayout(); title_block.setSpacing(0)
        title_block.addWidget(label("◈  SMART WAREHOUSE  /  SCADA",19,COLORS["text"],True))
        title_block.addWidget(label("AS/RS DIGITAL TWIN     •     4-WHEEL MECANUM     •     PYTHON SIMULATION",9,COLORS["muted"]))
        header.addLayout(title_block); header.addStretch()
        self.header_status=label("●  SYSTEM READY",11,COLORS["green"],True); header.addWidget(self.header_status)
        layout.addLayout(header)
        self.tabs=QTabWidget(); layout.addWidget(self.tabs,1)
        self.canvases: list[MapCanvas]=[]
        self.build_dashboard(); self.build_editor(); self.build_mecanum(); self.build_tasks(); self.build_reports(); self.build_config()
        self.timer=QTimer(self); self.timer.timeout.connect(self.tick_ui); self.timer.start(50)
        self.sim.event("SYSTEM","Khởi tạo mô phỏng kho và robot Mecanum")
        self.refresh(force=True)

    def add_map(self) -> MapCanvas:
        c=MapCanvas(self.sim); self.canvases.append(c)
        return c

    def build_dashboard(self):
        page=QWidget(); outer=QVBoxLayout(page); outer.setSpacing(10)
        metrics=QHBoxLayout(); self.metric_labels=[]
        for text,color in (("Tổng ô kệ",COLORS["blue"]),("Đã chứa",COLORS["green"]),("Còn trống",COLORS["amber"]),("Nhiệm vụ xong",COLORS["cyan"]),("Robot",COLORS["green"])):
            p, val=card(text,accent=color); metrics.addWidget(p); self.metric_labels.append(val)
        outer.addLayout(metrics)
        splitter=QSplitter(Qt.Orientation.Horizontal)
        self.dashboard_canvas=self.add_map(); splitter.addWidget(self.dashboard_canvas)
        right,rl=panel("LIVE MONITOR  /  GIÁM SÁT")
        self.dashboard_pos=label("",12,COLORS["text"]); rl.addWidget(self.dashboard_pos)
        self.dashboard_speed=label("",11,COLORS["muted"]); rl.addWidget(self.dashboard_speed)
        sep=QFrame(); sep.setFrameShape(QFrame.Shape.HLine); sep.setStyleSheet("background:#2e4660"); rl.addWidget(sep)
        rl.addWidget(label("ĐIỀU KHIỂN NHANH",10,COLORS["cyan"],True))
        rl.addWidget(button("▶  Mở Task Manager",lambda:self.tabs.setCurrentIndex(3),primary=True))
        rl.addWidget(button("▦  Thiết kế / sửa kho",lambda:self.tabs.setCurrentIndex(1)))
        rl.addWidget(button("◈  Xem động học xe",lambda:self.tabs.setCurrentIndex(2)))
        self.pause_dashboard=button("Ⅱ  Tạm dừng",self.toggle_pause); rl.addWidget(self.pause_dashboard)
        rl.addWidget(button("■  Dừng / Hủy nhiệm vụ hiện tại",self.stop_all,danger=True))
        rl.addWidget(label("NHẬT KÝ GẦN NHẤT",10,COLORS["cyan"],True))
        self.log_text=QTextEdit();self.log_text.setReadOnly(True);self.log_text.setMinimumHeight(140);rl.addWidget(self.log_text,1)
        splitter.addWidget(right);splitter.setStretchFactor(0,6);splitter.setStretchFactor(1,2)
        outer.addWidget(splitter,1)
        self.tabs.addTab(page,"TỔNG QUAN")

    def build_editor(self):
        page=QWidget(); lay=QHBoxLayout(page)
        left,tools=panel("WAREHOUSE EDITOR")
        left.setMaximumWidth(255)
        tools.addWidget(label("Chọn công cụ, sau đó click lên bản đồ để đặt đối tượng.",10,COLORS["muted"]))
        self.editor_buttons={}
        for key,text in (("select","⌖  Chọn ô / xem thông tin"),("rack","▣  Kệ lưu trữ"),("obstacle","⬟  Vật cản"),("inbound","⇥  Trạm nhập hàng"),("outbound","⇤  Trạm xuất hàng"),("home","⌂  Vị trí HOME"),("floor","⌫  Tẩy / sàn trống")):
            b=button(text);b.setCheckable(True);b.clicked.connect(lambda checked,k=key:self.set_tool(k))
            self.editor_buttons[key]=b;tools.addWidget(b)
        self.editor_buttons["select"].setChecked(True)
        tools.addWidget(label("Mỗi ô kệ chứa tối đa 1 kiện hàng trong bản mô phỏng.",10,COLORS["muted"]))
        tools.addWidget(label("KHỞI TẠO BẢN ĐỒ MỚI",10,COLORS["cyan"],True))
        dims=QGridLayout()
        self.new_cols=QSpinBox();self.new_cols.setRange(8,80);self.new_cols.setValue(26)
        self.new_rows=QSpinBox();self.new_rows.setRange(8,60);self.new_rows.setValue(18)
        self.new_resolution=QDoubleSpinBox();self.new_resolution.setRange(.1,2.0);self.new_resolution.setDecimals(2);self.new_resolution.setSingleStep(.05);self.new_resolution.setValue(.25)
        for i,(name,field) in enumerate((("Cột",self.new_cols),("Hàng",self.new_rows),("Mét/ô",self.new_resolution))):
            dims.addWidget(label(name,9,COLORS["muted"]),i,0);dims.addWidget(field,i,1)
        tools.addLayout(dims)
        tools.addWidget(button("＋  Tạo bản đồ trống",self.create_new_map))
        tools.addWidget(button("↺  Khôi phục kho mẫu",self.restore_demo))
        tools.addWidget(button("▧  Xuất ảnh bản đồ PNG",self.export_map_png))
        tools.addStretch()
        lay.addWidget(left)
        canvas_wrap,center=panel("SƠ ĐỒ KHO  /  ZOOM: CUỘN CHUỘT  •  PAN: CHUỘT GIỮA")
        self.editor_canvas=self.add_map();self.editor_canvas.clicked.connect(self.editor_click)
        center.addWidget(self.editor_canvas,1)
        lay.addWidget(canvas_wrap,1)
        right,rr=panel("THÔNG TIN Ô KHO")
        right.setMaximumWidth(290)
        self.selected_info=label("Chọn một ô trên bản đồ",12,COLORS["text"]);rr.addWidget(self.selected_info)
        rr.addWidget(label("Gán hàng hóa thủ công để chuẩn bị dữ liệu test.",10,COLORS["muted"]))
        rr.addWidget(label("MÃ SKU",10,COLORS["cyan"],True))
        self.editor_sku=QLineEdit();self.editor_sku.setPlaceholderText("SKU-001");rr.addWidget(self.editor_sku)
        rr.addWidget(label("TÊN HÀNG",10,COLORS["cyan"],True))
        self.editor_product=QLineEdit();self.editor_product.setPlaceholderText("Tên sản phẩm");rr.addWidget(self.editor_product)
        rr.addWidget(button("Lưu thông tin hàng trên kệ",self.save_cell_inventory,primary=True))
        rr.addWidget(button("Xóa hàng trên kệ",self.clear_cell_inventory))
        rr.addWidget(label("QUY ƯỚC MÀU",10,COLORS["cyan"],True))
        for txt in ("■ Xanh đậm: kệ trống", "■ Xanh ngọc: kệ có hàng", "■ Đỏ: vật cản", "■ Vàng: INBOUND", "■ Tím: OUTBOUND", "■ Xanh dương: HOME", "▧ Viền vàng: kệ đặt trước"):
            rr.addWidget(label(txt,10,COLORS["muted"]))
        rr.addStretch();lay.addWidget(right)
        self.tabs.addTab(page,"THIẾT KẾ KHO")

    def build_mecanum(self):
        page=QWidget();lay=QVBoxLayout(page)
        top=QHBoxLayout()
        top.addWidget(label("MECANUM  /  ODOMETRY & PATH PLANNING",12,COLORS["cyan"],True));top.addStretch()
        self.speed_selector=QComboBox();self.speed_selector.addItems(["1×", "2×", "5×", "10×"]);self.speed_selector.setCurrentIndex(1)
        top.addWidget(label("Tốc độ mô phỏng",10,COLORS["muted"]));top.addWidget(self.speed_selector)
        top.addWidget(button("⟳ Reset robot",self.reset_robot))
        top.addWidget(button("Ⅱ Tạm dừng",self.toggle_pause));lay.addLayout(top)
        middle=QSplitter(Qt.Orientation.Horizontal)
        map_group,ml=panel("A* NAVIGATION MAP  /  CLICK ĐỂ ĐẶT ĐÍCH KHI BẬT 'GOTO'")
        self.sim_canvas=self.add_map();self.sim_canvas.clicked.connect(self.sim_click);ml.addWidget(self.sim_canvas,1)
        checks=QHBoxLayout()
        self.goto_enabled=QCheckBox("Chế độ chọn đích GOTO");self.goto_enabled.setChecked(True);checks.addWidget(self.goto_enabled)
        checks.addWidget(label("W/A/S/D: tiến/trái/lùi/phải     Q/E: xoay     |     Click map để focus",9,COLORS["muted"]))
        ml.addLayout(checks);middle.addWidget(map_group)
        side,sl=panel("ĐIỀU KHIỂN & TRẠNG THÁI")
        side.setMinimumWidth(290)
        self.telemetry=label("",11,COLORS["text"]);sl.addWidget(self.telemetry)
        sl.addWidget(label("LỆNH JOG (NHẤN GIỮ)",10,COLORS["cyan"],True))
        move=QGridLayout()
        for text,r,c,cmd in (("↑",0,1,(1,0,0)),("←",1,0,(0,1,0)),("↓",1,1,(-1,0,0)),("→",1,2,(0,-1,0)),("↶ Q",2,0,(0,0,1)),("STOP",2,1,(0,0,0)),("↷ E",2,2,(0,0,-1))):
            b=button(text);b.pressed.connect(lambda v=cmd:self.set_manual(v));b.released.connect(lambda:self.set_manual((0,0,0)));move.addWidget(b,r,c)
        sl.addLayout(move)
        sl.addWidget(label("TỐC ĐỘ 4 BÁNH (rad/s)",10,COLORS["cyan"],True))
        self.wheel_labels=[]
        for name in ("FL", "FR", "RL", "RR"):
            t=label(f"{name}: 0.00 rad/s",11,COLORS["muted"]);self.wheel_labels.append(t);sl.addWidget(t)
        sl.addWidget(label("ENCODER 4× / 1320 CPR danh định",10,COLORS["cyan"],True))
        self.encoder_readout=label("",10,COLORS["muted"]);sl.addWidget(self.encoder_readout)
        sl.addWidget(label("Quỹ đạo xanh: pose thật. Vàng: encoder odometry. Nét đứt xanh lam: đường A*.",9,COLORS["muted"]))
        sl.addWidget(button("Mở cấu hình động học →",lambda:self.tabs.setCurrentIndex(5)))
        sl.addStretch();middle.addWidget(side);middle.setStretchFactor(0,5);middle.setStretchFactor(1,2)
        lay.addWidget(middle,1);self.tabs.addTab(page,"MÔ PHỎNG MECANUM")

    def build_tasks(self):
        page=QWidget();outer=QVBoxLayout(page)
        top=QSplitter(Qt.Orientation.Horizontal)
        ctrl,cl=panel("AS/RS  /  TẠO NHIỆM VỤ")
        ctrl.setMinimumWidth(275)
        cl.addWidget(label("LOẠI NHIỆM VỤ",10,COLORS["cyan"],True))
        self.task_action=QComboBox();self.task_action.addItems(["INBOUND — Nhập kho", "OUTBOUND — Xuất kho"]);self.task_action.currentIndexChanged.connect(self.task_action_changed);cl.addWidget(self.task_action)
        cl.addWidget(label("MÃ HÀNG (SKU)",10,COLORS["cyan"],True))
        self.task_sku=QLineEdit("SKU-005");cl.addWidget(self.task_sku)
        cl.addWidget(label("TÊN HÀNG",10,COLORS["cyan"],True))
        self.task_product=QLineEdit("Sản phẩm mới");cl.addWidget(self.task_product)
        cl.addWidget(label("SỐ KIỆN (1 KIỆN / Ô)",10,COLORS["cyan"],True))
        self.task_quantity=QSpinBox();self.task_quantity.setRange(1,50);self.task_quantity.setValue(1);cl.addWidget(self.task_quantity)
        cl.addWidget(button("＋  THÊM NHIỆM VỤ",self.queue_task,primary=True))
        cl.addWidget(button("▶  Chạy hàng đợi / Tiếp tục",self.resume_tasks))
        cl.addWidget(button("×  Hủy nhiệm vụ đang chọn",self.cancel_selected,danger=True))
        cl.addWidget(label("Thuật toán: chọn ô khả dụng có đường A* ngắn nhất; đặt trước ô ngay lúc tạo lệnh.",10,COLORS["muted"]))
        cl.addStretch();top.addWidget(ctrl)
        amap,al=panel("BẢN ĐỒ THỰC HIỆN NHIỆM VỤ")
        self.task_canvas=self.add_map();al.addWidget(self.task_canvas,1);top.addWidget(amap)
        arm,arm_lay=panel("ROBOT GANTRY X-Y-Z  /  MÔ PHỎNG")
        arm.setMinimumWidth(230)
        self.arm=ArmWidget(self.sim);arm_lay.addWidget(self.arm)
        self.arm_text=label("Cơ cấu gắp ảo, không phải tay gắp vật lý.",10,COLORS["muted"]);arm_lay.addWidget(self.arm_text)
        self.active_task_label=label("Chưa có nhiệm vụ",11,COLORS["text"]);arm_lay.addWidget(self.active_task_label)
        arm_lay.addStretch();top.addWidget(arm)
        top.setStretchFactor(0,2);top.setStretchFactor(1,5);top.setStretchFactor(2,2)
        outer.addWidget(top,3)
        lower,lo=panel("TASK QUEUE  /  LỊCH SỬ THỰC THI")
        self.task_table=QTableWidget(0,8)
        self.task_table.setHorizontalHeaderLabels(["ID","LOẠI","SKU","Ô KỆ","TRẠNG THÁI","T (s)","ĐƯỜNG (m)","THÔNG BÁO"])
        self.task_table.setAlternatingRowColors(True);self.task_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.task_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.task_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        lo.addWidget(self.task_table);outer.addWidget(lower,2)
        self.tabs.addTab(page,"AS/RS & NHIỆM VỤ")

    def build_reports(self):
        page=QWidget();lay=QVBoxLayout(page)
        head,hl=panel("ANALYTICS & REPORT GENERATION")
        hl.addWidget(label("Kết xuất dữ liệu mô phỏng ra Excel (.xlsx) và HTML (.html). File chỉ phản ánh trạng thái hiện tại, không phải số liệu ROS 2 thực tế.",11,COLORS["muted"]))
        buttons=QHBoxLayout();buttons.addWidget(button("↓ Xuất báo cáo Excel",lambda:self.export("xlsx"),primary=True))
        buttons.addWidget(button("↓ Xuất báo cáo HTML",lambda:self.export("html")))
        buttons.addWidget(button("↻ Làm mới dữ liệu",lambda:self.refresh(force=True)))
        hl.addLayout(buttons);lay.addWidget(head)
        metrics=QHBoxLayout();self.report_values=[]
        for metric in ("Nhiệm vụ", "Thành công", "Hủy / lỗi", "Quãng đường (m)", "Thời gian (s)"):
            box, val=card(metric,accent=COLORS["cyan"]);self.report_values.append(val);metrics.addWidget(box)
        lay.addLayout(metrics)
        tables=QSplitter(Qt.Orientation.Vertical)
        inventory,il=panel("INVENTORY  /  TỒN KHO")
        self.stock_table=QTableWidget(0,5);self.stock_table.setHorizontalHeaderLabels(["HÀNG", "CỘT", "SKU", "TÊN HÀNG", "ĐẶT TRƯỚC"])
        self.stock_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.stock_table.setAlternatingRowColors(True);self.stock_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers);il.addWidget(self.stock_table)
        tables.addWidget(inventory)
        events,el=panel("EVENT LOG / NHẬT KÝ VẬN HÀNH")
        self.event_table=QTableWidget(0,4);self.event_table.setHorizontalHeaderLabels(["THỜI GIAN", "LOẠI", "TASK ID", "NỘI DUNG"])
        self.event_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.event_table.setAlternatingRowColors(True);self.event_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        el.addWidget(self.event_table);tables.addWidget(events);tables.setSizes([230,230]);lay.addWidget(tables,1)
        self.tabs.addTab(page,"BÁO CÁO")

    def build_config(self):
        page=QWidget();lay=QHBoxLayout(page)
        scroll=QScrollArea();scroll.setWidgetResizable(True)
        body=QWidget();bodylay=QVBoxLayout(body)
        intro=label("Cấu hình mặc định từ robot AGV thực tế của nhóm. Có thể chỉnh, bấm 'ÁP DỤNG' để cập nhật mô phỏng. Các tần số UART/EKF/Nav2 là thông tin tham chiếu, phiên bản mô phỏng chạy theo Δt riêng.",11,COLORS["muted"])
        bodylay.addWidget(intro)
        self.config_fields={}
        groups=[("HÌNH HỌC / ĐỘNG HỌC",[
            ("radius","Bán kính hiệu dụng r (m)",.001,1.,5),("nominal_radius","Bán kính danh định (m)",.001,1.,5),
            ("half_wheelbase","Nửa wheelbase a (m)",.001,2.,4),("half_track","Nửa track b (m)",.001,2.,4),
            ("body_length","Dài thân (m)",.05,2.,3),("body_width","Rộng thân (m)",.05,2.,3),
            ("body_height","Cao thân (m)",.01,2.,3),("robot_mass","Khối lượng (kg)",.1,100.,2),
            ("clearance_margin","Biên an toàn (m)",0.,.3,3)]),
            ("MOTOR / ENCODER",[
            ("gear_ratio","Tỷ số truyền G",1.,300.,1),("encoder_ppr","Encoder PPR trục motor",1.,10000.,0),
            ("encoder_decode","Giải mã quadrature (1/2/4)",1.,4.,0),
            ("ticks_per_meter","Ticks/m hiệu chuẩn",100.,100000.,2),
            ("slip_factor_reference","Hệ số trượt đo tham chiếu",0.1,1.5,5),
            ("simulated_slip_percent","Độ trượt mô phỏng (%)",0.,60.,2)]),
            ("GIỚI HẠN ĐIỀU KHIỂN NAV2",[
            ("wheel_max_base","Tốc độ bánh base (rad/s)",.1,300.,2),
            ("wheel_max_nav","Tốc độ bánh mô phỏng/Nav2 (rad/s)",.1,300.,2),
            ("vx_max","Tốc độ trục X (m/s)",.01,5.,3),("vy_max","Tốc độ trục Y (m/s)",.01,5.,3),
            ("wz_max","Tốc độ góc Nav2 (rad/s)",.01,10.,3),
            ("base_wz_max","Tốc độ góc base (rad/s)",.01,10.,3),
            ("acceleration_x","Gia tốc X (m/s²)",.01,10.,3),
            ("acceleration_y","Gia tốc Y (m/s²)",.01,10.,3),
            ("acceleration_w","Gia tốc quay (rad/s²)",.01,10.,3)]),
            ("CHU KỲ / THỜI GIAN",[
            ("dt","Bước mô phỏng Δt (s)",.01,.2,3),("uart_dt","Chu kỳ UART (s)",.001,1.,3),
            ("base_dt","Chu kỳ base (s)",.001,1.,3),("ekf_dt","Chu kỳ EKF (s)",.001,1.,4),
            ("nav2_dt","Chu kỳ Nav2 (s)",.001,2.,3),
            ("nav2_prediction_horizon","Dự báo DWB sim_time (s)",.1,10.,2)])]
        for title, fields in groups:
            group=QGroupBox(title);form=QFormLayout(group);form.setLabelAlignment(Qt.AlignmentFlag.AlignLeft)
            for key,description,vmin,vmax,decimals in fields:
                value=getattr(self.sim.cfg,key)
                spin=QSpinBox() if decimals==0 else QDoubleSpinBox()
                spin.setRange(int(vmin),int(vmax)) if decimals==0 else spin.setRange(vmin,vmax)
                if decimals: spin.setDecimals(decimals)
                spin.setSingleStep(1 if decimals==0 else 10**(-min(decimals,3)))
                spin.setValue(value);self.config_fields[key]=spin
                form.addRow(label(description,10,COLORS["muted"]),spin)
            bodylay.addWidget(group)
        bodylay.addWidget(button("✓  ÁP DỤNG THÔNG SỐ CHO MÔ PHỎNG",self.apply_config,primary=True))
        bodylay.addStretch();scroll.setWidget(body);lay.addWidget(scroll,3)
        right,rl=panel("PROJECT  /  DỮ LIỆU")
        right.setMinimumWidth(295);right.setMaximumWidth(380)
        rl.addWidget(label("Dự án có thể lưu ra JSON, bao gồm cấu hình robot, ma trận kho, tồn kho và lịch sử. Nhiệm vụ dở dang sẽ được hủy khi mở lại file để không ghi nhận hàng đã di chuyển sai.",11,COLORS["muted"]))
        rl.addWidget(button("↓ Lưu dự án (.json)",self.save_project,primary=True))
        rl.addWidget(button("↑ Mở dự án (.json)",self.load_project))
        rl.addWidget(button("↺ Khôi phục mặc định xe",self.reset_config))
        rl.addWidget(label("CÔNG THỨC MECANUM",11,COLORS["cyan"],True))
        rl.addWidget(label("FL=(Vx−Vy−k·Wz)/r\nFR=(Vx+Vy+k·Wz)/r\nRL=(Vx+Vy−k·Wz)/r\nRR=(Vx−Vy+k·Wz)/r\n\nk = a + b = 0.175 m mặc định.",11,COLORS["text"]))
        rl.addWidget(label("CPR bánh = PPR × 4 × G = 1320. Giá trị 5173.75 ticks/m là hiệu chuẩn thực nghiệm nhập độc lập, không tự suy từ hệ số trượt 0.98508.",10,COLORS["muted"]))
        rl.addWidget(label("GIỚI HẠN PHIÊN BẢN",11,COLORS["cyan"],True))
        rl.addWidget(label("V1–V3 là mô phỏng 2D; chưa kết nối ESP32 / Raspberry Pi / ROS 2, chưa mô phỏng vật lý tải, động cơ và va chạm động lực học đầy đủ. Tab Real AGV sẽ bổ sung ở V4.",10,COLORS["muted"]))
        rl.addStretch();lay.addWidget(right,1)
        self.tabs.addTab(page,"CẤU HÌNH & FILE")

    def set_tool(self,tool):
        self.tool=tool
        for key,b in self.editor_buttons.items(): b.setChecked(key==tool)

    def editor_click(self,row,col):
        self.selected_rc=row,col
        cell=self.sim.wh.cells[row][col]
        if self.tool!="select":
            try:
                if self.sim.active: raise ValueError("Không sửa bản đồ trong khi đang chạy nhiệm vụ AS/RS")
                if self.sim.wh.grid_at(self.sim.pose.x,self.sim.pose.y)==(row,col) and self.tool in ("rack","obstacle"):
                    raise ValueError("Không đặt vật cản ngay vị trí AGV")
                self.sim.wh.put((row,col),self.tool)
                self.sim.on_map_changed()
                self.sim.event("MAP",f"Cập nhật ô ({row+1},{col+1}) → {self.tool}")
            except ValueError as exc: self.warning(str(exc))
        cell=self.sim.wh.cells[row][col]
        self.selected_info.setText(f"Ô hàng {row+1} / cột {col+1}\nLoại: {cell.kind.upper()}\nTrạng thái: {'CÓ HÀNG' if cell.sku else 'TRỐNG'}\nĐặt trước: {cell.reserved_by or 'Không'}")
        self.editor_sku.setText(cell.sku);self.editor_product.setText(cell.product)
        self.refresh(force=True)

    def save_cell_inventory(self):
        if not self.selected_rc: return self.warning("Hãy chọn một ô kệ")
        cell=self.sim.wh.cell(self.selected_rc)
        if cell.kind!="rack": return self.warning("Chỉ được gán hàng cho ô kệ")
        if cell.reserved_by: return self.warning("Ô đang được đặt trước")
        if self.sim.active: return self.warning("Không thay đổi tồn kho khi đang chạy nhiệm vụ")
        sku=self.editor_sku.text().strip().upper()
        if not sku: return self.warning("Vui lòng nhập mã SKU")
        cell.sku=sku;cell.product=self.editor_product.text().strip() or sku
        self.sim.event("INVENTORY",f"Gán thủ công {sku} vào ô {self.selected_rc}")
        self.editor_click(*self.selected_rc)

    def clear_cell_inventory(self):
        if not self.selected_rc: return self.warning("Hãy chọn một ô kệ")
        cell=self.sim.wh.cell(self.selected_rc)
        if cell.kind!="rack" or cell.reserved_by or self.sim.active: return self.warning("Chỉ xóa hàng ở kệ không bị đặt trước và khi AGV không làm nhiệm vụ")
        cell.sku="";cell.product=""
        self.sim.event("INVENTORY",f"Xóa hàng tại {self.selected_rc}")
        self.editor_click(*self.selected_rc)

    def create_new_map(self):
        if QMessageBox.question(self,"Tạo kho mới","Tạo ma trận kho trống và xóa toàn bộ phiên mô phỏng hiện tại?") != QMessageBox.StandardButton.Yes:
            return
        self.sim=Simulation(Warehouse(cols=self.new_cols.value(),rows=self.new_rows.value(),resolution=self.new_resolution.value()),self.sim.cfg)
        self.rebind_sim()
        self.sim.event("SYSTEM","Đã tạo ma trận kho mới. Hãy đặt INBOUND, OUTBOUND, HOME và kệ hàng")
        self.refresh(force=True)

    def export_map_png(self):
        path,_=QFileDialog.getSaveFileName(self,"Xuất ảnh sơ đồ kho","warehouse_map.png","PNG image (*.png)")
        if path:
            if self.editor_canvas.grab().save(path,"PNG"):
                self.statusBar().showMessage(f"Đã lưu ảnh: {path}",10000)
            else:
                self.warning("Không thể lưu ảnh bản đồ")

    def restore_demo(self):
        if QMessageBox.question(self,"Xác nhận","Khôi phục kho mẫu? Toàn bộ nhiệm vụ và hàng hóa hiện tại sẽ bị thay thế.") != QMessageBox.StandardButton.Yes: return
        self.sim=Simulation(Warehouse.demo(),self.sim.cfg)
        self.rebind_sim()
        self.sim.event("SYSTEM","Đã khôi phục kho mẫu")
        self.refresh(force=True)

    def reset_robot(self):
        if self.sim.active: return self.warning("Hãy hủy hoặc hoàn thành nhiệm vụ trước khi reset pose")
        self.sim.stop_navigation();self.sim.reset_pose();self.sim.mode="IDLE";self.sim.paused=False
        self.sim.event("SYSTEM","Reset pose về HOME và encoder về 0")
        self.refresh(force=True)

    def sim_click(self,row,col):
        if not self.goto_enabled.isChecked(): return
        if self.sim.goto((row,col)): self.refresh(force=True)
        else: self.warning(self.sim.last_error)

    def set_manual(self,direction):
        if self.sim.active: return
        if direction != (0,0,0):
            self.sim.route=[];self.sim.goal=None;self.sim.mode="IDLE"
        cfg=self.sim.cfg
        self.sim.manual=(direction[0]*cfg.vx_max,direction[1]*cfg.vy_max,direction[2]*cfg.wz_max)

    def task_action_changed(self,index):
        self.task_product.setEnabled(index==0)

    def queue_task(self):
        try:
            sku=self.task_sku.text();qt=self.task_quantity.value()
            if self.task_action.currentIndex()==0: jobs=self.sim.queue_inbound(sku,self.task_product.text(),qt)
            else: jobs=self.sim.queue_outbound(sku,qt)
            self.sim.event("TASK",f"Đã xếp hàng đợi {len(jobs)} nhiệm vụ")
            self.refresh(force=True)
        except ValueError as exc: self.warning(str(exc))

    def resume_tasks(self):
        self.sim.paused=False
        if self.sim.mode=="BLOCKED" and not self.sim.retry_blocked():
            self.warning("Đường đi vẫn bị chặn. Sửa bản đồ trước khi chạy lại")
        self.refresh(force=True)

    def cancel_selected(self):
        row=self.task_table.currentRow()
        if row<0: return self.warning("Chọn một hàng trong bảng nhiệm vụ")
        id_item=self.task_table.item(row,0)
        if id_item:
            try: self.sim.cancel(id_item.text())
            except ValueError as exc: self.warning(str(exc))
        self.refresh(force=True)

    def toggle_pause(self):
        self.sim.paused=not self.sim.paused
        self.sim.event("SYSTEM","TẠM DỪNG mô phỏng" if self.sim.paused else "TIẾP TỤC mô phỏng")
        self.refresh(force=True)

    def stop_all(self):
        self.sim.stop_navigation();self.refresh(force=True)

    def _read_config(self) -> RobotConfig:
        data={key:spin.value() for key,spin in self.config_fields.items()}
        cfg=RobotConfig(**data)
        if cfg.encoder_decode not in (1,2,4): raise ValueError("Encoder decode phải là 1, 2 hoặc 4")
        cfg.validate()
        return cfg

    def apply_config(self):
        try:
            cfg=self._read_config()
            if self.sim.active: raise ValueError("Không đổi thông số khi đang thực thi AS/RS")
            if not self.sim.wh.walkable_at(self.sim.pose.x,self.sim.pose.y,cfg):
                raise ValueError("Thông số thân xe mới không vừa vị trí robot hiện tại")
            self.sim.cfg=cfg
            self.sim.on_map_changed()
            self.sim.event("CONFIG","Đã áp dụng cấu hình xe vào mô phỏng")
            self.refresh(force=True)
            QMessageBox.information(self,"Đã áp dụng","Đã cập nhật thông số động học, động lực giới hạn và encoder.")
        except Exception as exc: self.warning(str(exc))

    def reset_config(self):
        default=RobotConfig()
        for key,field in self.config_fields.items(): field.setValue(getattr(default,key))
        self.apply_config()

    def save_project(self):
        path,_=QFileDialog.getSaveFileName(self,"Lưu dự án","smart_warehouse_project.json","JSON (*.json)")
        if path:
            try: self.sim.save(path);self.statusBar().showMessage(f"Đã lưu: {path}",10000)
            except Exception as exc:self.warning(str(exc))

    def load_project(self):
        path,_=QFileDialog.getOpenFileName(self,"Mở dự án","","JSON (*.json)")
        if path:
            try:
                self.sim=Simulation.load(path)
                self.rebind_sim()
                for key,field in self.config_fields.items():field.setValue(getattr(self.sim.cfg,key))
                self.refresh(force=True)
            except Exception as exc:self.warning(f"Không đọc được file: {exc}")

    def rebind_sim(self):
        for canvas in self.canvases: canvas.sim=self.sim;canvas.selected=None;canvas.zoom=1.0;canvas.pan=QPointF(0,0)
        self.arm.sim=self.sim
        self.selected_rc=None

    def export(self,kind:str):
        ext="xlsx" if kind=="xlsx" else "html"
        path,_=QFileDialog.getSaveFileName(self,"Xuất báo cáo",f"report_scada_{datetime.now():%Y%m%d_%H%M%S}.{ext}",
            "Excel workbook (*.xlsx)" if kind=="xlsx" else "HTML report (*.html)")
        if path:
            try:
                if kind=="xlsx":export_excel(self.sim,path)
                else:export_html(self.sim,path)
                QMessageBox.information(self,"Xuất báo cáo",f"Đã xuất báo cáo:\n{path}")
            except Exception as exc:self.warning(f"Lỗi xuất báo cáo: {exc}")

    def warning(self,message:str):
        QMessageBox.warning(self,"Smart Warehouse SCADA",message)

    def tick_ui(self):
        speed=int(self.speed_selector.currentText().replace("×",""))
        try:
            for _ in range(speed): self.sim.tick(self.sim.cfg.dt)
        except Exception as exc:
            self.sim.paused=True
            self.sim.event("ERROR",f"Mô phỏng đã tạm dừng vì lỗi: {exc}")
        self.ui_counter+=1
        self.refresh(force=self.ui_counter%10==0)

    def refresh(self,force:bool=False):
        stats=self.sim.wh.stats();finished=sum(j.status=="DONE" for j in self.sim.jobs)
        vals=[str(stats["racks"]),str(stats["used"]),str(stats["free"]),str(finished),
              "PAUSED" if self.sim.paused else self.sim.mode]
        for w,v in zip(self.metric_labels,vals):w.setText(v)
        p=self.sim.pose;odom=self.sim.odom
        self.dashboard_pos.setText(f"X: {p.x:6.3f} m    Y: {p.y:6.3f} m\nYAW: {math.degrees(p.yaw):6.1f}°\nODOM: ({odom.x:.3f}; {odom.y:.3f}) m\nQUÃNG ĐƯỜNG: {self.sim.total_distance:.2f} m")
        self.dashboard_speed.setText(f"T mô phỏng: {self.sim.clock:.1f} s  |  Vx: {self.sim.vx:.3f}  Vy: {self.sim.vy:.3f}  Wz: {self.sim.wz:.3f}")
        self.telemetry.setText(f"POSE THỰC\nX: {p.x:.3f} m   Y: {p.y:.3f} m\nYaw: {math.degrees(p.yaw):.1f}°\n\nODOMETRY ENCODER\nX: {odom.x:.3f} m   Y: {odom.y:.3f} m\nYaw: {math.degrees(odom.yaw):.1f}°\n\nSai lệch vị trí: {math.dist((p.x,p.y),(odom.x,odom.y)):.3f} m\nA*: {len(self.sim.route)} nút")
        for t,name,w in zip(self.wheel_labels,("FL","FR","RL","RR"),self.sim.wheels): t.setText(f"{name}   {w:+7.3f} rad/s")
        self.encoder_readout.setText("    ".join(f"{n}: {v:+d}" for n,v in zip(("FL","FR","RL","RR"),self.sim.encoders)))
        self.arm_text.setText(f"Tiến độ thao tác: {self.sim.arm_progress*100:.0f}%" if self.sim.arm_action else "Tay gắp X-Y-Z mô phỏng (không có phần cứng)")
        self.active_task_label.setText(f"ACTIVE: {self.sim.active.task_id} / {self.sim.active.status}" if self.sim.active else "Không có nhiệm vụ đang chạy")
        self.header_status.setText("●  PAUSED" if self.sim.paused else "●  "+self.sim.mode)
        self.header_status.setStyleSheet(f"color:{COLORS['amber'] if self.sim.paused else COLORS['red'] if self.sim.mode=='BLOCKED' else COLORS['green']}")
        self.pause_dashboard.setText("▶  Tiếp tục" if self.sim.paused else "Ⅱ  Tạm dừng")
        for canvas in self.canvases:canvas.update()
        self.arm.update()
        if force:
            tail=self.sim.logs[-35:]
            self.log_text.setPlainText("\n".join(f"[{e['sim_time']:06.1f}s] {e['type']}: {e['details']}" for e in tail))
            cursor=self.log_text.textCursor();cursor.movePosition(cursor.MoveOperation.End);self.log_text.setTextCursor(cursor)
            self.populate_tasks();self.populate_reports()
        self.statusBar().showMessage(f"SIMULATION • {self.sim.message} • T={self.sim.clock:.1f}s")

    @staticmethod
    def fill_table(table:QTableWidget, rows:list[list[object]]):
        selected=table.currentRow()
        table.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j,value in enumerate(row):
                item=QTableWidgetItem(str(value))
                if j==0: item.setForeground(QColor(COLORS["cyan"]))
                table.setItem(i,j,item)
        if 0<=selected<len(rows):table.selectRow(selected)

    def populate_tasks(self):
        jobs=self.sim.jobs
        self.fill_table(self.task_table,[[j.task_id,j.action,j.sku,f"R{j.rack[0]+1}-C{j.rack[1]+1}",j.status,
                                           f"{j.simulated_seconds:.1f}",f"{j.distance_m:.2f}",j.error or "—"] for j in jobs])

    def populate_reports(self):
        jobs=self.sim.jobs
        vals=[str(len(jobs)),str(sum(j.status=="DONE" for j in jobs)),str(sum(j.status in ("CANCELLED","BLOCKED") for j in jobs)),f"{self.sim.total_distance:.2f}",f"{self.sim.clock:.1f}"]
        for w,v in zip(self.report_values,vals):w.setText(v)
        inventory=[]
        for r,c in self.sim.wh.racks():
            cell=self.sim.wh.cell((r,c))
            inventory.append([r+1,c+1,cell.sku or "—",cell.product or "—",cell.reserved_by or "—"])
        self.fill_table(self.stock_table,inventory)
        self.fill_table(self.event_table,[[e.get("time",""),e.get("type",""),e.get("task_id","") or "—",e.get("details","")] for e in self.sim.logs[-300:]])


def run():
    app=QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window=MainWindow()
    window.show()
    return app.exec()
