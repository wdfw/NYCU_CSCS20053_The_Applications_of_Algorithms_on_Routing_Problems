#!/bin/python3
import sys
from PyQt5.QtWidgets import QApplication, QMainWindow, QGraphicsView, QGraphicsScene, QVBoxLayout, QWidget, QLabel, QHBoxLayout, QPushButton, QFileDialog, QGraphicsItemGroup, QGraphicsPolygonItem, QGraphicsLineItem, QComboBox
from PyQt5.QtCore import Qt, QPointF
from PyQt5.QtGui import QPen, QBrush, QColor, QPolygonF

GRID_SIZE = 10
LAYERS = 1
MAX_NET = 100000

class CustomGraphicsView(QGraphicsView):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.main_window = parent
        self.grid_size = GRID_SIZE
        self.setFocusPolicy(Qt.StrongFocus)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setMinimumSize(600, 350)

    def mouseMoveEvent(self, event):
        if self.main_window:
            pos = self.mapToScene(event.pos())
            self.main_window.status_label.setText(f"Mouse position: ({pos.x()/self.grid_size:.2f}, {pos.y()/self.grid_size:.2f})")
        super().mouseMoveEvent(event)

    def wheelEvent(self, event):
        if event.modifiers() == Qt.ControlModifier:
            factor = 1.2 if event.angleDelta().y() > 0 else 0.8
            self.scale(factor, factor)
        elif event.modifiers() == Qt.ShiftModifier:
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - event.angleDelta().y())
        else:
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - event.angleDelta().y())

    def keyPressEvent(self, event):
        step = 50
        if event.key() == Qt.Key_Left:
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - step)
        elif event.key() == Qt.Key_Right:
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() + step)
        elif event.key() == Qt.Key_Up:
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - step)
        elif event.key() == Qt.Key_Down:
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() + step)
        else:
            super().keyPressEvent(event)

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Global Router Congestion Map")
        self.scene = QGraphicsScene()
        self.view = CustomGraphicsView(self)
        self.view.setScene(self.scene)
        self.view.setMouseTracking(True)
        self.status_label = QLabel("Mouse position: (0.00, 0.00)")
        self.status_label.setAlignment(Qt.AlignRight)
        
        # File selection buttons
        self.file1_button = QPushButton("Select File 1")
        self.file1_button.clicked.connect(self.select_file1)
        self.file2_button = QPushButton("Select File 2")
        self.file2_button.clicked.connect(self.select_file2)
        self.load_button = QPushButton("Load Files")
        self.load_button.clicked.connect(self.load_files)
        
        self.heat_map = False
        self.layer_combo = QComboBox()
        self.layer_combo.currentIndexChanged.connect(self.change_layer)
        
        file_layout = QHBoxLayout()
        file_layout.addWidget(self.file1_button)
        file_layout.addWidget(self.file2_button)
        file_layout.addWidget(self.load_button)
        file_layout.addWidget(QLabel("Layer:"))
        file_layout.addWidget(self.layer_combo)
        
        layout = QVBoxLayout()
        layout.addLayout(file_layout)
        layout.addWidget(self.view)
        layout.addWidget(self.status_label)
        
        central_widget = QWidget()
        central_widget.setLayout(layout)
        self.setCentralWidget(central_widget)
        
        self.file1_path = None
        self.file2_path = None
        self.layers = []  # List to hold layer items
        self.grid_size = GRID_SIZE

        self.total_overflow = 0 
    def select_file1(self):
        self.file1_path, _ = QFileDialog.getOpenFileName(self, "Select File 1")
    
    def select_file2(self):
        self.file2_path, _ = QFileDialog.getOpenFileName(self, "Select File 2")
    
    def load_files(self):
    

        if self.file1_path and self.file2_path:
            # Parse files - user will implement
            data1 = self.parse_file1(self.file1_path)
            self.data1 = data1
            if not self.heat_map :
                data2 = self.parse_file2(data1, self.file2_path)
            else :
                data2 = self.parse_heat_map(data1, self.file2_path)

            # Create layers
            self.create_layers(data1, data2)
            # Create grid
            self.create_grid()
    
    def parse_file1(self, path):
        fp = open(path, "r")
        ret = []

        resolutionFlag = False
        for line in fp.readlines() :
            line = line.replace("\n", " ")
            line = line.replace("\t", " ")
            if not len(line) : continue 
            if "grid" in line :
                ret = [int(r) for r in [v for v in line.split(" ") if len(v)][1:]]
            elif "via spacing" in line :
                resolutionFlag = True 
            elif resolutionFlag :
                resolutionFlag = False 
                ret = ret + [int(r) for r in [v for v in line.split(" ") if len(v)]]
        return ret

    def parse_heat_map(self, data1, file2_path) :
        fp = open(file2_path, "r")
        num_layers = 1
        grids = [[[[0,0,0,0] for i in range(data1[0])] for j in range(data1[1])] for j in range(num_layers)]

        for line in fp.readlines() :
            if not len(line) : continue 
            line = line.replace(",", " ")
            line = line.replace("[", " ")
            line = line.replace("]", " ")
            line = line.replace("\n", " ")
            line = line.replace("\t", " ")
            
            line = [int(v) for v in line.split(" ") if len(v)]
            x, y, z, rd, ld, ud, dd, rc, lc, uc, dc = line
            if z!=0 :
                raise ValueError("Only one layer supported for heat map")
            grids[z][y][x][0] = rd/rc if rc != 0 else -1 if rd == 0 else float('inf')
            grids[z][y][x][1] = ld/lc if lc != 0 else -1 if ld == 0 else float('inf')
            grids[z][y][x][2] = ud/uc if uc != 0 else -1 if ud == 0 else float('inf')
            grids[z][y][x][3] = dd/dc if dc != 0 else -1 if dd == 0 else float('inf')
        return grids
    
    def parse_file2(self, data1, path):
        #data: x, y, z, bx, by, wx, wy
        fp = open(path, "r")
        grids = [[[[0,0,0,0] for i in range(data1[0])] for j in range(data1[1])] for j in range(LAYERS)]

        splitedFlag = True

        combinedPositions = {}
        netCount = 0
        for line in fp.readlines() :
            if not len(line) : continue 
            if "!" in line :
                if netCount>=MAX_NET :
                    break
                splitedFlag = True 
                continue 

            if splitedFlag :
                line = [v for v in line.split(" ") if len(v)]
                name = line[0]
                id = int(line[1])
                netCount += 1
                # num_of_net = int(line[2]) 
                combinedPositions[id] = set()
                splitedFlag = False 
            else :
                line = line.replace(",", " ")
                line = line.replace("-", " ")
                line = line.replace("(", " ")
                line = line.replace(")", " ")
                line = line.replace("\n", " ")
                line = line.replace("\t", " ")
                
                line = [int(v) for v in line.split(" ") if len(v)]
                line[0] = (line[0]-data1[3])//data1[5]
                line[1] = (line[1]-data1[4])//data1[6]
                line[3] = (line[3]-data1[3])//data1[5]
                line[4] = (line[4]-data1[4])//data1[6]
                p1 = tuple(line[:3])
                p2 = tuple(line[3:])
                
                x1, y1, z1 = p1 
                x2, y2, z2 = p2
                z1 += 1 
                z2 += 1
                
                if x1 == x2:
                    if y1<y2 :
                        while y1+1<=y2 :
                            grids[z1][y1][x1][3] += 1
                            grids[z1][y1+1][x1][2] += 1

                            grids[0][y1][x1][3] += 1
                            grids[0][y1+1][x1][2] += 1
                            y1 += 1
                    else:
                        while y1-1>=y2 :
                            grids[z1][y1][x1][2] += 1
                            grids[z1][y1-1][x1][3] += 1
                            grids[0][y1][x1][2] += 1
                            grids[0][y1-1][x1][3] += 1
                            y1 -= 1
                elif y1==y2 :
                    if x1<x2 :
                        while x1+1<=x2 :
                            grids[z1][y1][x1][0] += 1
                            grids[z1][y1][x1+1][1] += 1
                            grids[0][y1][x1][0] += 1
                            grids[0][y1][x1+1][1] += 1
                            x1 += 1
                    else:
                        while x1-1>=x2 : 
                            grids[z1][y1][x1][1] += 1
                            grids[z1][y1][x1-1][0] += 1
                            grids[0][y1][x1][1] += 1
                            grids[0][y1][x1-1][0] += 1
                            x1 -= 1

        return grids
    
    def create_layers(self, data1, data2):
        # Clear previous layers
        for layer in self.layers:
            self.scene.removeItem(layer)
        self.layers = []
        
        num_layers = len(data2)
        # max_density = max((density for layer in data2 for row in layer for cell in row for density in cell), default=0)
        # max_density = min(max_density, 1)  
        max_density = 1.0  # Since we are using ratios for heat map, max density is effectively 1
        
        self.layer_combo.clear()

        self.layer_combo.addItem(f"Combined Layer")

        for i in range(1, num_layers):
            self.layer_combo.addItem(f"Layer {i+1}")
        
        for z in range(num_layers):
            layer_group = QGraphicsItemGroup()
            for y in range(data1[1]):
                for x in range(data1[0]):
                    densities = data2[z][y][x]
                    if not densities:
                        continue

                    base_x = x * self.grid_size
                    base_y = y * self.grid_size
                    mid_x = base_x + self.grid_size / 2
                    mid_y = base_y + self.grid_size / 2

                    def heat_color(ratio):
                        if ratio == -1 :
                            return QColor(128, 128, 128)  # Light gray for zero density
                        if ratio <= 0:
                            return QColor(255, 255, 255)
                        if ratio < 0.25:
                            t = ratio / 0.25
                            return QColor(0, int(255 * t), 255)
                        if ratio < 0.5:
                            t = (ratio - 0.25) / 0.25
                            return QColor(0, 255, int(255 * (1 - t)))
                        if ratio < 0.75:
                            t = (ratio - 0.5) / 0.25
                            return QColor(int(255 * t), 255, 0)
                        if ratio <= 1:
                            t = (ratio - 0.75) / 0.25
                            return QColor(255, int(255 * (1 - t)), 0)
                        self.total_overflow += 1
                        return QColor(0, 0, 0)

                    for direction, density in enumerate(densities):
                        
                        ratio = density / max_density
                        if direction == 1:  # LEFT
                            points = [QPointF(base_x, base_y), QPointF(base_x, base_y + self.grid_size), QPointF(mid_x, mid_y)]
                        elif direction == 0:  # RIGHT
                            points = [QPointF(base_x + self.grid_size, base_y), QPointF(base_x + self.grid_size, base_y + self.grid_size), QPointF(mid_x, mid_y)]
                        elif direction == 3:  # UP
                            points = [QPointF(base_x, base_y), QPointF(base_x + self.grid_size, base_y), QPointF(mid_x, mid_y)]
                        elif direction == 2:  # DOWN
                            points = [QPointF(base_x, base_y + self.grid_size), QPointF(base_x + self.grid_size, base_y + self.grid_size), QPointF(mid_x, mid_y)]

                        color = heat_color(ratio)
                        triangle = QGraphicsPolygonItem(QPolygonF(points))
                        triangle.setBrush(QBrush(color))
                        triangle.setPen(QPen(Qt.NoPen))
                        layer_group.addToGroup(triangle)
                        
            print(f"Total overflow: {self.total_overflow}")
            self.scene.addItem(layer_group)
            self.layers.append(layer_group)
            layer_group.setVisible(z == 0)  # Show only the first layer initially
        
        self.layer_combo.setCurrentIndex(0)
    
    def change_layer(self):
        current = self.layer_combo.currentIndex()
        for i, layer in enumerate(self.layers):
            layer.setVisible(i == current)
    
    def create_grid(self):
        # Set scene rect based on data
        if hasattr(self, 'data1') and self.data1:
            width = self.data1[0] * self.grid_size
            height = self.data1[1] * self.grid_size
            self.scene.setSceneRect(0, 0, width, height)
        
        # Create grid lines for reference
        for x in range(0, int(self.scene.sceneRect().width()) + self.grid_size, self.grid_size):
            line = QGraphicsLineItem(x, 0, x, self.scene.sceneRect().height())
            line.setPen(QPen(Qt.gray, 0.5))
            self.scene.addItem(line)
        for y in range(0, int(self.scene.sceneRect().height()) + self.grid_size, self.grid_size):
            line = QGraphicsLineItem(0, y, self.scene.sceneRect().width(), y)
            line.setPen(QPen(Qt.gray, 0.5))
            self.scene.addItem(line)
    
    def wheelEvent(self, event):
        if event.modifiers() == Qt.ControlModifier:
            factor = 1.2 if event.angleDelta().y() > 0 else 0.8
            self.view.scale(factor, factor)
        elif event.modifiers() == Qt.ShiftModifier:
            delta = event.angleDelta().y()
            self.view.horizontalScrollBar().setValue(self.view.horizontalScrollBar().value() - delta)
        else:
            super().wheelEvent(event)
    
    def keyPressEvent(self, event):
        step = 50  # pixels to scroll
        if event.key() == Qt.Key_Left:
            self.view.horizontalScrollBar().setValue(self.view.horizontalScrollBar().value() - step)
        elif event.key() == Qt.Key_Right:
            self.view.horizontalScrollBar().setValue(self.view.horizontalScrollBar().value() + step)
        elif event.key() == Qt.Key_Up:
            self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().value() - step)
        elif event.key() == Qt.Key_Down:
            self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().value() + step)
        else:
            super().keyPressEvent(event)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    if len(sys.argv) >= 3:
        window.file1_path = sys.argv[1]
        window.file2_path = sys.argv[2]
        if "-h" in sys.argv :
            window.heat_map = True 
        
        window.load_files()
    window.show()
    sys.exit(app.exec_())