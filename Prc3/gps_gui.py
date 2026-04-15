import serial
import math
import sys
import threading
import tkinter as tk
from PIL import Image, ImageTk
import time

# ──────────────────────────────────────────────────────────────
#  NUEVO ① — Mapa electrónico
#  Carga el fichero UTM_Norte, UTM_Este, Vel_Max y expone
#  nearest_point(x, y) → (utm_norte, utm_este, vel_max, idx)
# ──────────────────────────────────────────────────────────────
class ElectronicMap:
    def __init__(self, filepath):
        self.points = []   # lista de (norte, este, vel_max)
        with open(filepath, 'r') as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                parts = line.split()
                if len(parts) >= 3:
                    norte = float(parts[0])
                    este  = float(parts[1])
                    vmax  = float(parts[2])
                    self.points.append((norte, este, vmax))

    def nearest_point(self, utm_este, utm_norte):
        """Devuelve (norte, este, vel_max, idx) del punto más cercano."""
        best_idx  = 0
        best_dist = float('inf')
        for i, (n, e, v) in enumerate(self.points):
            d = math.sqrt((e - utm_este)**2 + (n - utm_norte)**2)
            if d < best_dist:
                best_dist = d
                best_idx  = i
        n, e, v = self.points[best_idx]
        return n, e, v, best_idx


# ──────────────────────────────────────────────────────────────
#  NUEVO ② — Detector de sentido de marcha
#  Acumula los últimos índices visitados en el mapa y decide
#  si se avanza en sentido creciente (horario) o decreciente
#  (antihorario). Usa un buffer deslizante para robustez.
# ──────────────────────────────────────────────────────────────
class DirectionDetector:
    BUFFER = 8          # cuántos índices recientes usar
    MIN_DELTA = 2       # salto mínimo de índice para decidir

    def __init__(self, map_length):
        self.map_length  = map_length
        self._history    = []
        self.direction   = None   # 'CW' | 'CCW' | None

    def update(self, idx):
        self._history.append(idx)
        if len(self._history) > self.BUFFER:
            self._history.pop(0)

        if len(self._history) < 2:
            return

        # Diferencia circular entre el primer y último índice del buffer
        first = self._history[0]
        last  = self._history[-1]
        delta = last - first

        # Corrección para wrap-around del circuito cerrado
        half = self.map_length // 2
        if delta >  half: delta -= self.map_length
        if delta < -half: delta += self.map_length

        if abs(delta) >= self.MIN_DELTA:
            self.direction = 'CW' if delta > 0 else 'CCW'


# ──────────────────────────────────────────────────────────────
#  Código original — GPS (sin cambios)
# ──────────────────────────────────────────────────────────────
class GPS:
    def __init__(self, port='/dev/ttyACM0', baudrate=9600):
            self.port = port
            self.baudrate = baudrate
            self.ser = None
            self.running = False
            self.thread = None
            self.lock = threading.Lock()
            self.current_data = {
                'hh': None, 'mm': None, 'ss': None, 
                'lat': None, 'lon': None, 
                'x': None, 'y': None,
                'speed': 0.0, 'angle': 0.0
            }
            self.last_x = None
            self.last_y = None
            self.last_t = None

    def start(self):
        if(self.running): return
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.running = True
            self.thread = threading.Thread(target=self.read_loop, daemon=True)
            self.thread.start()
        except(serial.SerialException) as e:
            raise RuntimeError(f"Failed to open serial port: {e}")

    def stop(self):
        self.running = False
        if(self.thread): self.thread.join()
        if(self.ser): self.ser.close()

    def get_data(self):
        with(self.lock):
            return self.current_data.copy()

    def read_loop(self):
        alpha = 0.15
        while(self.running):
            try:
                line = self.ser.readline().decode('ascii', errors='replace').strip()
                if(line):
                    data = self.parse_line(line)
                    if(data and data['lat'] and data['lon']):
                        new_x, new_y = self.gk_projection(data['lat'], data['lon'])
                        curr_t = time.time()
                        
                        with(self.lock):
                            if(self.current_data['x'] is None):
                                self.current_data['x'] = new_x
                                self.current_data['y'] = new_y
                                self.current_data['speed'] = 0.0
                                self.current_data['angle'] = 0.0
                            else:
                                self.current_data['x'] = alpha * new_x + (1 - alpha) * self.current_data['x']
                                self.current_data['y'] = alpha * new_y + (1 - alpha) * self.current_data['y']
                            
                            if(self.last_t is not None):
                                dt = curr_t - self.last_t
                                dx = self.current_data['x'] - self.last_x
                                dy = self.current_data['y'] - self.last_y
                                dist = math.sqrt(dx**2 + dy**2)
                                
                                if(dt > 0):
                                    inst_speed = dist / dt
                                    self.current_data['speed'] = alpha * inst_speed + (1 - alpha) * self.current_data['speed']
                                
                                if(dist > 0.1):
                                    inst_angle = math.degrees(math.atan2(dx, dy))
                                    self.current_data['angle'] = alpha * inst_angle + (1 - alpha) * self.current_data['angle']

                            self.current_data.update({'hh':data['hh'], 'mm':data['mm'], 'ss':data['ss'], 'lat':data['lat'], 'lon':data['lon']})
                            
                        self.last_x, self.last_y, self.last_t = self.current_data['x'], self.current_data['y'], curr_t
            except(Exception) as e:
                if(self.running): print(f"Error: {e}")

    def parse_line(self, line):
        fields = line.split(',')
        if fields[0] == '$GPGGA' and len(fields) >= 10:
            hh, mm, ss = None, None, None
            if fields[1]:
                time = fields[1]
                hh = (int(time[:2]) + 1) % 24
                mm = int(time[2:4])
                ss = int(time[4:6])

            lat, lon = None, None
            if fields[2] and fields[3] and fields[4] and fields[5]:
                lat_deg = float(fields[2][:2])
                lat_min = float(fields[2][2:])
                lat = lat_deg + (lat_min / 60.0)
                if fields[3] == 'S': lat = -lat

                lon_deg = float(fields[4][:3])
                lon_min = float(fields[4][3:])
                lon = lon_deg + (lon_min / 60.0)
                if fields[5] == 'W': lon = -lon

            return {'hh': hh, 'mm': mm, 'ss': ss, 'lat': lat, 'lon': lon}
        return None

    def gk_projection(self, lat, lon):
        a = 6378137.0
        f = 1 / 298.25722
        b = a * (1 - f)
        e2 = (a**2 - b**2) / a**2
        ep2 = (a**2 - b**2) / b**2

        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)

        huso = int((lon + 180) / 6.0) + 1
        lon0_deg = huso * 6 - 183
        lon0_rad = math.radians(lon0_deg)

        N = a / math.sqrt(1 - e2 * math.sin(lat_rad)**2)
        T = math.tan(lat_rad)**2
        C = ep2 * math.cos(lat_rad)**2
        A = math.cos(lat_rad) * (lon_rad - lon0_rad)

        m1 = (1 - (e2 / 4) - (3 * e2**2 / 64) - (5 * e2**3 / 256)) * lat_rad
        m2 = (3 * e2 / 8 + 3 * e2**2 / 32 + 45 * e2**3 / 1024) * math.sin(2 * lat_rad)
        m3 = (15 * e2**2 / 256 + 45 * e2**3 / 1024) * math.sin(4 * lat_rad)
        m4 = (35 * e2**3 / 3072) * math.sin(6 * lat_rad)
        M = a * (m1 - m2 + m3 - m4)
    
        x_pos = 0.9996 * N * (
            A +
            (1 - T + C) * A**3 / 6 +
            (5 - 18 * T + T**2 + 72 * C - 58 * ep2) * A**5 / 120
        ) + 500000

        y_pos = 0.9996 * (
            M + N * math.tan(lat_rad) * (
                A**2 / 2 +
                (5 - T + 9 * C + 4 * C**2) * A**4 / 24 +
                (61 - 58 * T + T**2 + 600 * C - 330 * ep2) * A**6 / 720
            )
        )
        return x_pos, y_pos


# ──────────────────────────────────────────────────────────────
#  Código original — GpsMock (sin cambios)
# ──────────────────────────────────────────────────────────────
class GpsMock:
    def __init__(self, speed=25.0):
        self.waypoints = [
            (446390, 4470855), # insia
            (446160, 4471000), # ar izq
            (446660, 4471000), # ar der
            (446660, 4470700), # ab der
            (446160, 4470700), # ab izq
        ]
        self.speed = float(speed)
        self.current_target_idx = 1 if(len(self.waypoints) > 1) else 0
        self.running = False
        self.thread = None
        self.lock = threading.Lock()
        
        start_x, start_y = self.waypoints[0]
        self.pos_x = float(start_x)
        self.pos_y = float(start_y)
        
        self.current_data = {
            'hh': 0, 'mm': 0, 'ss': 0, 
            'lat': 40.4167, 'lon': -3.7033, 
            'x': self.pos_x, 'y': self.pos_y,
            'speed': 0.0, 'angle': 0.0
        }

    def start(self):
        if(self.running): return
        self.running = True
        self.thread = threading.Thread(target=self.simulate, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if(self.thread): self.thread.join()

    def get_data(self):
        with(self.lock):
            return self.current_data.copy()

    def simulate(self):
        dt = 0.05
        while(self.running):
            target_x, target_y = self.waypoints[self.current_target_idx]
            
            dx = target_x - self.pos_x
            dy = target_y - self.pos_y
            dist = math.sqrt(dx**2 + dy**2)
            step = self.speed * dt
            
            angle = math.degrees(math.atan2(dx, dy))
            
            if(dist <= step):
                self.pos_x = float(target_x)
                self.pos_y = float(target_y)
                self.current_target_idx = (self.current_target_idx + 1) % len(self.waypoints)
            else:
                self.pos_x += (dx / dist) * step
                self.pos_y += (dy / dist) * step
            
            fake_lat = 40.4167 + (self.pos_y - 512) / 111111.0
            fake_lon = -3.7033 + (self.pos_x - 512) / (111111.0 * math.cos(math.radians(40.4167)))
            t = time.localtime()
            
            with(self.lock):
                self.current_data.update({
                    'x': self.pos_x,
                    'y': self.pos_y,
                    'lat': fake_lat,
                    'lon': fake_lon,
                    'speed': self.speed,
                    'angle': angle,
                    'hh': t.tm_hour,
                    'mm': t.tm_min,
                    'ss': t.tm_sec
                })
                
            time.sleep(dt)


# ──────────────────────────────────────────────────────────────
#  Constantes de pantalla/mapa (sin cambios)
# ──────────────────────────────────────────────────────────────
SCREEN_WIDTH  = 800
SCREEN_HEIGHT = 600
SCALE_X = 3.4
SCALE_Y = 3.2
REF_UTM_X = 446390
REF_UTM_Y = 4470856
REF_PX_U  = 820
REF_PX_V  = 480

# ──────────────────────────────────────────────────────────────
#  NUEVO ③ — Constantes del widget de velocidad
# ──────────────────────────────────────────────────────────────
SPEED_WIDGET_Y      = SCREEN_HEIGHT - 60   # posición vertical del widget
SPEED_WIDGET_X      = 10                   # margen izquierdo
SPEED_WIDGET_W      = SCREEN_WIDTH - 20    # ancho total
SPEED_WIDGET_H      = 46                   # alto de la barra
SPEED_ZONE_MARGIN   = 0.10                 # ±10 % alrededor del límite


# ──────────────────────────────────────────────────────────────
#  GpsGui — igual que antes + widget de velocidad y sentido
# ──────────────────────────────────────────────────────────────
class GpsGui:
    def __init__(self, root, gps_instance, emap=None):
        self.root = root
        self.gps  = gps_instance
        # NUEVO: recibimos el mapa (puede ser None para funcionar sin él)
        self.emap = emap
        self.direction_detector = (
            DirectionDetector(len(emap.points)) if emap else None
        )

        self.canvas = tk.Canvas(root, width=SCREEN_WIDTH, height=SCREEN_HEIGHT, bg='black')
        self.canvas.pack()

        # — elementos originales —
        self.map_img = ImageTk.PhotoImage(Image.open("resources/insia_utm.png"))
        self.map_id  = self.canvas.create_image(0, 0, image=self.map_img, anchor="nw")

        self.arrow_pil = Image.open("resources/arrow_64x64.png")
        self.arrow_tk  = ImageTk.PhotoImage(self.arrow_pil)
        self.arrow_id  = self.canvas.create_image(
            SCREEN_WIDTH // 2, SCREEN_HEIGHT // 2,
            image=self.arrow_tk, anchor="center"
        )

        self.text_id = self.canvas.create_text(
            10, 10, anchor="nw",
            fill="white", font=("Monospace", 12, "bold")
        )

        # El texto de velocidad original lo mantenemos arriba-izquierda
        # (ya no lo usamos como indicador principal, pero lo dejamos
        #  por compatibilidad con el resto del código original)
        self.speed_id = self.canvas.create_text(
            10, SCREEN_HEIGHT - 70,
            anchor="sw",
            fill="white",
            font=("Monospace", 11)
        )

        # NUEVO ③ — Widget de velocidad (tres rectángulos coloreados)
        bx = SPEED_WIDGET_X
        by = SPEED_WIDGET_Y
        bw = SPEED_WIDGET_W
        bh = SPEED_WIDGET_H
        third = bw // 3

        self.rect_green  = self.canvas.create_rectangle(
            bx,          by, bx + third,     by + bh,
            fill='green', outline=''
        )
        self.rect_yellow = self.canvas.create_rectangle(
            bx + third,  by, bx + 2*third,   by + bh,
            fill='#888800', outline=''
        )
        self.rect_red    = self.canvas.create_rectangle(
            bx + 2*third, by, bx + bw,        by + bh,
            fill='#660000', outline=''
        )

        # Texto centrado en la zona amarilla (velocidad actual)
        self.speed_center_id = self.canvas.create_text(
            bx + bw // 2, by + bh // 2,
            text="-- km/h",
            fill="black",
            font=("Monospace", 18, "bold"),
            anchor="center"
        )

        # Texto de dirección de marcha (esquina superior derecha)
        self.dir_id = self.canvas.create_text(
            SCREEN_WIDTH - 10, 10,
            anchor="ne",
            fill="cyan",
            font=("Monospace", 12, "bold"),
            text=""
        )

    # ── lógica del widget de color ──────────────────────────────
    def _update_speed_widget(self, speed_kmh, vmax_kmh):
        """
        Activa los colores según el rango:
          verde  → velocidad < límite * (1 - MARGIN)
          amarillo → dentro del ±MARGIN del límite
          rojo   → velocidad > límite * (1 + MARGIN)
        """
        low  = vmax_kmh * (1 - SPEED_ZONE_MARGIN)
        high = vmax_kmh * (1 + SPEED_ZONE_MARGIN)

        dim_green  = '#1a4d1a'
        dim_yellow = '#4d4d00'
        dim_red    = '#4d0000'

        if speed_kmh < low:
            cg, cy, cr = 'green',   dim_yellow, dim_red
        elif speed_kmh <= high:
            cg, cy, cr = dim_green, 'yellow',   dim_red
        else:
            cg, cy, cr = dim_green, dim_yellow, 'red'

        self.canvas.itemconfig(self.rect_green,  fill=cg)
        self.canvas.itemconfig(self.rect_yellow, fill=cy)
        self.canvas.itemconfig(self.rect_red,    fill=cr)
        self.canvas.itemconfig(
            self.speed_center_id,
            text=f"{speed_kmh:.1f} km/h",
            fill='black' if cy == 'yellow' else 'white'
        )

    # ── refresh (misma firma que antes, solo ampliado) ──────────
    def refresh(self):
        data = self.gps.get_data()

        if data['x'] is not None and data['y'] is not None:
            gps_x, gps_y = data['x'], data['y']

            # — original —
            self.canvas.itemconfig(
                self.text_id,
                text=f"LAT: {data['lat']:.4f}\nLON: {data['lon']:.4f}",
                fill="white"
            )

            speed_ms   = data['speed']
            speed_kmh  = speed_ms * 3.6

            self.canvas.itemconfig(
                self.speed_id,
                text=f"v={speed_kmh:.1f} km/h"
            )

            rotated = self.arrow_pil.rotate(-data['angle'], resample=Image.BICUBIC)
            self.arrow_tk = ImageTk.PhotoImage(rotated)
            self.canvas.itemconfig(self.arrow_id, image=self.arrow_tk)

            u_gps = REF_PX_U + (gps_x - REF_UTM_X) * SCALE_X
            v_gps = REF_PX_V + (REF_UTM_Y - gps_y) * SCALE_Y

            map_screen_x = (SCREEN_WIDTH  // 2) - u_gps
            map_screen_y = (SCREEN_HEIGHT // 2) - v_gps
            self.canvas.coords(self.map_id, map_screen_x, map_screen_y)

            # — NUEVO ③ — consultar mapa y actualizar widget —
            if self.emap is not None:
                _, _, vmax, idx = self.emap.nearest_point(gps_x, gps_y)

                # actualizar detector de sentido
                if self.direction_detector:
                    self.direction_detector.update(idx)
                    direction = self.direction_detector.direction
                    dir_text = {
                        'CW':  '⟳ Horario',
                        'CCW': '⟲ Antihorario',
                        None:  ''
                    }.get(direction, '')
                    self.canvas.itemconfig(self.dir_id, text=dir_text)

                self._update_speed_widget(speed_kmh, vmax)

        else:
            self.canvas.itemconfig(self.text_id, text="Waiting for GPS", fill="red")
            self.canvas.itemconfig(self.speed_id, text="")
            self.canvas.itemconfig(self.speed_center_id, text="-- km/h", fill="white")

        self.root.after(33, self.refresh)


# ──────────────────────────────────────────────────────────────
#  main — igual que antes, solo cargamos el mapa si existe
# ──────────────────────────────────────────────────────────────
def main():
    port     = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    map_file = sys.argv[2] if len(sys.argv) > 2 else 'resources/Mapa_Electronico.txt'

    # Cargar mapa electrónico (opcional: si no existe, la GUI funciona igual)
    emap = None
    try:
        emap = ElectronicMap(map_file)
        print(f"Mapa cargado: {len(emap.points)} puntos desde '{map_file}'")
    except FileNotFoundError:
        print(f"Aviso: mapa '{map_file}' no encontrado. Widget de velocidad desactivado.")

    gps = GPS(port, 9600)
    gps = GpsMock()

    root = tk.Tk()
    root.title("GPS — Práctica 3")

    gui = GpsGui(root, gps, emap=emap)

    def on_closing():
        gps.stop()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_closing)

    try:
        gps.start()
        gui.refresh()
        root.mainloop()
    except KeyboardInterrupt:
        on_closing()


if __name__ == "__main__":
    main()