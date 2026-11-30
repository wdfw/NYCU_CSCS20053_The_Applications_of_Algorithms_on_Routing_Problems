from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QLineEdit, QPushButton, QRadioButton, QButtonGroup, QListWidget,
    QGroupBox, QMessageBox, QFileDialog, QGraphicsView, QGraphicsScene,
    QGraphicsRectItem, QGraphicsItem
)
from PyQt5.QtGui import QBrush, QColor, QPen
from PyQt5.QtCore import Qt, QPointF
from pathlib import Path
from typing import List, Tuple, Dict, Optional
import sys

Point3D = Tuple[int, int, int]
Tile = Tuple[int, int, int, int]
NetDef = Dict[str, object]

NET_COLORS = [
    QColor("#1f77b4"),
    QColor("#ff7f0e"),
    QColor("#2ca02c"),
    QColor("#d62728"),
    QColor("#9467bd"),
    QColor("#8c564b"),
    QColor("#e377c2"),
    QColor("#7f7f7f"),
    QColor("#bcbd22"),
    QColor("#17becf"),
]


def normalize_edge(a: Point3D, b: Point3D) -> Tuple[Point3D, Point3D]:
    return (a, b) if a <= b else (b, a)


def obstacle_capacity_adjustments(
    obstacles: List[Point3D],
    width: int,
    height: int,
    layers: int,
) -> List[Tuple[int, int, int, int, int, int, int]]:
    adjustments: List[Tuple[int, int, int, int, int, int, int]] = []
    seen = set()
    directions = [(1, 0), (-1, 0), (0, 1), (0, -1)]

    for x, y, z in obstacles:
        for dx, dy in directions:
            nx = x + dx
            ny = y + dy
            nz = z
            if nx < 0 or nx >= width or ny < 0 or ny >= height:
                continue
            a, b = normalize_edge((x, y, z), (nx, ny, nz))
            if (a, b) not in seen:
                seen.add((a, b))
                adjustments.append((*a, *b, 0))
    return adjustments


def write_gr_file(
    output_path: Path,
    grid_size: Tuple[int, int, int],
    vertical_capacity: List[int],
    horizontal_capacity: List[int],
    minimum_width: List[int],
    minimum_spacing: List[int],
    via_spacing: List[int],
    tiles: List[Tile],
    nets: List[NetDef],
    obstacles: List[Point3D],
):
    width, height, layers = grid_size
    if len(vertical_capacity) != layers or len(horizontal_capacity) != layers:
        raise ValueError("vertical_capacity and horizontal_capacity must match number of layers")
    if len(minimum_width) != layers or len(minimum_spacing) != layers or len(via_spacing) != layers:
        raise ValueError("minimum/via parameter lists must match number of layers")

    adjustments = obstacle_capacity_adjustments(obstacles, width, height, layers)

    with output_path.open("w", encoding="utf-8") as fp:
        fp.write(f"grid {width} {height} {layers}\n")
        fp.write("vertical capacity")
        for cap in vertical_capacity:
            fp.write(f" {cap}")
        fp.write("\n")

        fp.write("horizontal capacity")
        for cap in horizontal_capacity:
            fp.write(f" {cap}")
        fp.write("\n")

        fp.write("minimum width")
        for w in minimum_width:
            fp.write(f" {w}")
        fp.write("\n")

        fp.write("minimum spacing")
        for s in minimum_spacing:
            fp.write(f" {s}")
        fp.write("\n")

        fp.write("via spacing")
        for v in via_spacing:
            fp.write(f" {v}")
        fp.write("\n")

        for tile in tiles:
            fp.write("{} {} {} {}\n".format(*tile))

        fp.write(f"num net {len(nets)}\n")
        for net in nets:
            name = net["name"]
            net_id = net["id"]
            pin_count = len(net["pins"])
            min_width = net["minimum_width"]
            fp.write(f"{name} {net_id} {pin_count} {min_width}\n")
            for x, y, z in net["pins"]:
                fp.write(f"{x} {y} {z}\n")

        fp.write(f"{len(adjustments)}\n")
        for x1, y1, z1, x2, y2, z2, reduced in adjustments:
            fp.write(f"{x1} {y1} {z1} {x2} {y2} {z2} {reduced}\n")


class CellItem(QGraphicsRectItem):
    def __init__(self, x: int, y: int, size: int, parent_gui=None):
        super().__init__(0, 0, size, size)
        self.gui = parent_gui
        self.x = x
        self.y = y
        self.setPen(QPen(Qt.black))
        self.setBrush(QBrush(Qt.white))
        self.setAcceptHoverEvents(True)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self.gui is not None:
            self.gui.on_cell_clicked(self.x, self.y)
        super().mousePressEvent(event)


class GeneratorGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("GR Generator 2 (Qt5)")
        self.cell_size = 30
        self.grid_cells: Dict[Tuple[int, int], str] = {}
        self.cell_items: Dict[Tuple[int, int], CellItem] = {}
        self.cell_colors: Dict[Tuple[int, int], QColor] = {}
        self.net_colors: Dict[int, QColor] = {}
        self.grid_width = 10
        self.grid_height = 10
        self.layers = 1
        self.current_mode = "pin"
        self.selected_net_id: Optional[int] = None
        self.nets: List[NetDef] = []
        self.tiles: List[Tile] = [(0, 0, 1, 1)]

        self._build_ui()
        self._initialize_grid()

    def _build_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # Control panel
        control_layout = QHBoxLayout()
        control_layout.addWidget(QLabel("Width:"))
        self.width_edit = QLineEdit("10")
        control_layout.addWidget(self.width_edit)
        control_layout.addWidget(QLabel("Height:"))
        self.height_edit = QLineEdit("10")
        control_layout.addWidget(self.height_edit)
        control_layout.addWidget(QLabel("Layers:"))
        self.layer_edit = QLineEdit("1")
        control_layout.addWidget(self.layer_edit)
        control_layout.addWidget(QLabel("V Cap:"))
        self.vcap_edit = QLineEdit("2")
        control_layout.addWidget(self.vcap_edit)
        control_layout.addWidget(QLabel("H Cap:"))
        self.hcap_edit = QLineEdit("2")
        control_layout.addWidget(self.hcap_edit)
        create_btn = QPushButton("Create Grid")
        create_btn.clicked.connect(self.create_grid)
        control_layout.addWidget(create_btn)
        control_layout.addStretch()
        main_layout.addLayout(control_layout)

        # Mode selection
        mode_group = QGroupBox("Edit Mode")
        mode_layout = QHBoxLayout(mode_group)
        self.mode_group = QButtonGroup(mode_group)
        pin_radio = QRadioButton("Pin")
        pin_radio.setChecked(True)
        pin_radio.toggled.connect(lambda: self.set_mode("pin"))
        self.mode_group.addButton(pin_radio)
        mode_layout.addWidget(pin_radio)
        obstacle_radio = QRadioButton("Obstacle")
        obstacle_radio.toggled.connect(lambda: self.set_mode("obstacle"))
        self.mode_group.addButton(obstacle_radio)
        mode_layout.addWidget(obstacle_radio)
        erase_radio = QRadioButton("Erase")
        erase_radio.toggled.connect(lambda: self.set_mode("erase"))
        self.mode_group.addButton(erase_radio)
        mode_layout.addWidget(erase_radio)
        main_layout.addWidget(mode_group)

        # Net management
        net_group = QGroupBox("Nets")
        net_layout = QHBoxLayout(net_group)
        self.net_list = QListWidget()
        self.net_list.itemSelectionChanged.connect(self.on_net_selected)
        net_layout.addWidget(self.net_list)
        net_btn_layout = QVBoxLayout()
        add_net_btn = QPushButton("Add Net")
        add_net_btn.clicked.connect(self.add_net)
        net_btn_layout.addWidget(add_net_btn)
        remove_net_btn = QPushButton("Remove Net")
        remove_net_btn.clicked.connect(self.remove_net)
        net_btn_layout.addWidget(remove_net_btn)
        net_layout.addLayout(net_btn_layout)
        main_layout.addWidget(net_group)

        # Tile setting
        tile_layout = QHBoxLayout()
        tile_layout.addWidget(QLabel("Tile (x y w h):"))
        self.tile_edit = QLineEdit("0 0 1 1")
        tile_layout.addWidget(self.tile_edit)
        set_tile_btn = QPushButton("Set Tile")
        set_tile_btn.clicked.connect(self.set_tile)
        tile_layout.addWidget(set_tile_btn)
        main_layout.addLayout(tile_layout)

        # Canvas
        self.scene = QGraphicsScene()
        self.view = QGraphicsView(self.scene)
        self.view.setMinimumSize(400, 400)
        main_layout.addWidget(self.view)

        # Bottom buttons
        bottom_layout = QHBoxLayout()
        generate_btn = QPushButton("Generate .gr")
        generate_btn.clicked.connect(self.generate_file)
        bottom_layout.addWidget(generate_btn)
        self.status_label = QLabel("Ready")
        bottom_layout.addWidget(self.status_label)
        bottom_layout.addStretch()
        main_layout.addLayout(bottom_layout)

    def _initialize_grid(self):
        self.grid_cells.clear()
        self.cell_items.clear()
        self.cell_colors.clear()
        self.scene.clear()
        self._draw_grid()

    def _draw_grid(self):
        width = self.grid_width
        height = self.grid_height
        size = self.cell_size
        for y in range(height):
            for x in range(width):
                item = CellItem(x, y, size, parent_gui=self)
                item.setPos(x * size, y * size)
                self.scene.addItem(item)
                self.cell_items[(x, y)] = item
                self.grid_cells[(x, y)] = "empty"

    def create_grid(self):
        try:
            width = int(self.width_edit.text())
            height = int(self.height_edit.text())
            layers = int(self.layer_edit.text())
        except ValueError:
            QMessageBox.warning(self, "Invalid Input", "Width, height, and layers must be integers.")
            return
        if width <= 0 or height <= 0 or layers <= 0:
            QMessageBox.warning(self, "Invalid Input", "Width, height, and layers must be positive.")
            return
        self.grid_width = width
        self.grid_height = height
        self.layers = layers
        self._initialize_grid()
        self.status_label.setText(f"Grid {width}x{height}, layers {layers} created")

    def _parse_capacity_values(self, text: str) -> Optional[List[int]]:
        cleaned = text.replace(',', ' ').strip()
        if not cleaned:
            return None
        try:
            values = [int(token) for token in cleaned.split()]
        except ValueError:
            return None
        if len(values) == 1:
            return [values[0]] * self.layers
        if len(values) == self.layers:
            return values
        return None

    def set_mode(self, mode: str):
        self.current_mode = mode
        self.status_label.setText(f"Mode: {mode}")

    def add_net(self):
        from PyQt5.QtWidgets import QDialog, QFormLayout, QDialogButtonBox
        dialog = QDialog(self)
        dialog.setWindowTitle("Add Net")
        layout = QFormLayout(dialog)
        name_edit = QLineEdit(f"N{len(self.nets)}")
        layout.addRow("Name:", name_edit)
        width_edit = QLineEdit("1")
        layout.addRow("Minimum width:", width_edit)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addRow(buttons)
        if dialog.exec_() == QDialog.Accepted:
            name = name_edit.text().strip()
            if not name:
                QMessageBox.warning(self, "Invalid", "Net name cannot be empty.")
                return
            try:
                min_width = int(width_edit.text())
            except ValueError:
                QMessageBox.warning(self, "Invalid", "Minimum width must be an integer.")
                return
            net_id = len(self.nets)
            net = {"name": name, "id": net_id, "minimum_width": min_width, "pins": []}
            self.nets.append(net)
            self.net_colors[net_id] = NET_COLORS[net_id % len(NET_COLORS)]
            self.net_list.addItem(f"{net_id}: {name}")
            self.net_list.setCurrentRow(net_id)
            self.selected_net_id = net_id
            self.status_label.setText(f"Added net {name}")

    def remove_net(self):
        current = self.net_list.currentRow()
        if current < 0:
            return
        self.nets.pop(current)
        self.net_list.takeItem(current)
        self._reassign_net_ids()
        self.status_label.setText("Removed selected net")

    def _reassign_net_ids(self):
        self.net_list.clear()
        for idx, net in enumerate(self.nets):
            net["id"] = idx
            self.net_list.addItem(f"{idx}: {net['name']}")
            self.net_colors[idx] = NET_COLORS[idx % len(NET_COLORS)]
        self.selected_net_id = 0 if self.nets else None
        if self.nets:
            self.net_list.setCurrentRow(0)

    def on_net_selected(self):
        current = self.net_list.currentRow()
        if current >= 0:
            self.selected_net_id = current
            self.status_label.setText(f"Selected net {current}")

    def set_tile(self):
        text = self.tile_edit.text().strip()
        try:
            parts = [int(x) for x in text.split()]
            if len(parts) != 4:
                raise ValueError
            self.tiles = [tuple(parts)]
            self.status_label.setText("Tile set")
        except ValueError:
            QMessageBox.warning(self, "Invalid tile", "Tile must be four integers: x y w h")

    def on_cell_clicked(self, x: int, y: int):
        mode = self.current_mode
        item = self.cell_items[(x, y)]
        if mode == "obstacle":
            self.grid_cells[(x, y)] = "obstacle"
            item.setBrush(QBrush(Qt.black))
            self._remove_pin_from_cell(x, y)
        elif mode == "pin":
            if self.selected_net_id is None:
                QMessageBox.information(self, "No net selected", "Add and select a net before placing pins.")
                return
            self.grid_cells[(x, y)] = "pin"
            color = self.net_colors[self.selected_net_id]
            item.setBrush(QBrush(color))
            self._set_pin_for_net(x, y, self.selected_net_id)
        elif mode == "erase":
            self.grid_cells[(x, y)] = "empty"
            item.setBrush(QBrush(Qt.white))
            self._remove_pin_from_cell(x, y)

    def _set_pin_for_net(self, x: int, y: int, net_id: int):
        for net in self.nets:
            if (x, y, 1) in net["pins"]:
                net["pins"].remove((x, y, 1))
        self.nets[net_id]["pins"].append((x, y, 1))

    def _remove_pin_from_cell(self, x: int, y: int):
        for net in self.nets:
            if (x, y, 1) in net["pins"]:
                net["pins"].remove((x, y, 1))

    def generate_file(self):
        if not self.nets:
            QMessageBox.warning(self, "No nets", "Please add at least one net before generating.")
            return
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "Save GR file",
            str(Path(__file__).resolve().parent.parent / "testcase"),
            "GR files (*.gr);;All files (*.*)"
        )
        if not filename:
            return

        width = self.grid_width
        height = self.grid_height
        layers = self.layers
        vertical_capacity = self._parse_capacity_values(self.vcap_edit.text())
        horizontal_capacity = self._parse_capacity_values(self.hcap_edit.text())
        if vertical_capacity is None or horizontal_capacity is None:
            QMessageBox.warning(self, "Invalid Input", "Vertical and horizontal capacities must be integers. Use one value or one value per layer.")
            return
        minimum_width = [1] * layers
        minimum_spacing = [1] * layers
        via_spacing = [1] * layers
        obstacles = [
            (x, y, 1)
            for (x, y), state in self.grid_cells.items()
            if state == "obstacle"
        ]

        try:
            write_gr_file(
                Path(filename),
                (width, height, layers),
                vertical_capacity,
                horizontal_capacity,
                minimum_width,
                minimum_spacing,
                via_spacing,
                self.tiles,
                self.nets,
                obstacles,
            )
            self.status_label.setText(f"Saved {filename}")
            QMessageBox.information(self, "Saved", f"GR file saved to {filename}")
        except Exception as exc:
            QMessageBox.critical(self, "Error", str(exc))


def main():
    app = QApplication(sys.argv)
    window = GeneratorGUI()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
#python3 generator/generator2.py