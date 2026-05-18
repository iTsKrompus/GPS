from logging import root

import serial
import math
import sys
import threading
import tkinter as tk
from PIL import Image, ImageTk
import time
import os
import io
import urllib.request
import urllib.error
from queue import Queue, Empty

# ──────────────────────────────────────────────────────────────
#  ElectronicMap
# ──────────────────────────────────────────────────────────────
class ElectronicMap:
    def __init__(self, filepath):
        self.points = []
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

    def nearest_point(self, utm_este, utm_norte, last_idx=None, direction=None):
        N = len(self.points)

        if last_idx is None or direction is None:
            candidates = range(N)
        else:
            WINDOW_SIZE = N // 5
            BACK_MARGIN = 10
            step = 1 if direction == 'CW' else -1
            candidates = []
            for k in range(-BACK_MARGIN, WINDOW_SIZE):
                candidates.append((last_idx + step * k) % N)

        best_idx  = candidates[0]
        best_dist = float('inf')
        for i in candidates:
            n, e, v = self.points[i]
            d = math.sqrt((e - utm_este)**2 + (n - utm_norte)**2)
            if d < best_dist:
                best_dist = d
                best_idx  = i

        n, e, v = self.points[best_idx]
        return n, e, v, best_idx



class DirectionDetector:
    CONFIRM_VOTES = 6   # votos consecutivos iguales para confirmar y bloquear

    def __init__(self, points):
        self.points    = points
        self.direction = None    # 'CW' | 'CCW' | None
        self._locked   = False
        self._votes    = []

    def reset(self):
        """Desbloquea el detector para que detecte el nuevo sentido."""
        self._locked   = False
        self._votes    = []
        print("[DirectionDetector] Reset — esperando nuevo sentido")

    def update(self, idx, vehicle_angle_deg):
        if vehicle_angle_deg is None:
            return

        N         = len(self.points)
        n0, e0, _ = self.points[idx]
        n1, e1, _ = self.points[(idx + 1) % N]
        map_angle = math.degrees(math.atan2(e1 - e0, n1 - n0))

        diff = (vehicle_angle_deg - map_angle + 180) % 360 - 180
        vote = 'CCW' if abs(diff) < 90 else 'CW'

        if self._locked:
            # Si  votos consecutivos del sentido opuesto bloqueado, se ajusta y confirma el nuevo sentido
            if vote != self.direction:
                self._opposite_votes = getattr(self, '_opposite_votes', 0) + 1
                if self._opposite_votes >= self.CONFIRM_VOTES:
                    self.direction = vote
                    self._opposite_votes = 0
                    print(f"[DirectionDetector] Cambio de sentido detectado en ruta: {self.direction}")
            else:
                self._opposite_votes = 0
            return

        # Reiniciar racha si el voto cambia
        if self._votes and self._votes[-1] != vote:
            self._votes = []

        self._votes.append(vote)

        if len(self._votes) >= self.CONFIRM_VOTES:
            self.direction         = vote
            self._locked           = True
            self._opposite_votes   = 0
            print(f"[DirectionDetector] Confirmado y bloqueado: {self.direction}")


# ──────────────────────────────────────────────────────────────
#  GPS
# ──────────────────────────────────────────────────────────────
class GPS:
    def __init__(self, port='/dev/ttyACM0', baudrate=9600):
        self.port     = port
        self.baudrate = baudrate
        self.ser      = None
        self.running  = False
        self.thread   = None
        self.lock     = threading.Lock()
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
        if self.running: return
        try:
            self.ser     = serial.Serial(self.port, self.baudrate, timeout=1)
            self.running = True
            self.thread  = threading.Thread(target=self.read_loop, daemon=True)
            self.thread.start()
        except serial.SerialException as e:
            raise RuntimeError(f"Failed to open serial port: {e}")

    def stop(self):
        self.running = False
        if self.thread: self.thread.join()
        if self.ser:    self.ser.close()

    def get_data(self):
        with self.lock:
            return self.current_data.copy()

    def read_loop(self):
        alpha = 1.0
        while self.running:
            try:
                line = self.ser.readline().decode('ascii', errors='replace').strip()
                if line:
                    data = self.parse_line(line)
                    if data and data['lat'] and data['lon']:
                        new_x, new_y = self.gk_projection(data['lat'], data['lon'])
                        curr_t = time.time()

                        with self.lock:
                            if self.current_data['x'] is None:
                                self.current_data['x'] = new_x
                                self.current_data['y'] = new_y
                                self.current_data['speed'] = 0.0
                                self.current_data['angle'] = 0.0
                            else:
                                self.current_data['x'] = alpha * new_x + (1 - alpha) * self.current_data['x']
                                self.current_data['y'] = alpha * new_y + (1 - alpha) * self.current_data['y']

                            if self.last_t is not None:
                                dt   = curr_t - self.last_t
                                dx   = self.current_data['x'] - self.last_x
                                dy   = self.current_data['y'] - self.last_y
                                dist = math.sqrt(dx**2 + dy**2)
                                if dt > 0:
                                    inst_speed = dist / dt
                                    self.current_data['speed'] = alpha * inst_speed + (1 - alpha) * self.current_data['speed']
                                if dist > 0.1:
                                    inst_angle = math.degrees(math.atan2(dx, dy))
                                    self.current_data['angle'] = alpha * inst_angle + (1 - alpha) * self.current_data['angle']

                            self.current_data.update({
                                'hh': data['hh'], 'mm': data['mm'], 'ss': data['ss'],
                                'lat': data['lat'], 'lon': data['lon']
                            })

                        self.last_x = self.current_data['x']
                        self.last_y = self.current_data['y']
                        self.last_t = curr_t
            except Exception as e:
                if self.running: print(f"Error: {e}")

    def parse_line(self, line):
        fields = line.split(',')
        if fields[0] == '$GPGGA' and len(fields) >= 10:
            hh = mm = ss = None
            if fields[1]:
                hh = (int(fields[1][:2]) + 1) % 24
                mm = int(fields[1][2:4])
                ss = int(fields[1][4:6])
            lat = lon = None
            if fields[2] and fields[3] and fields[4] and fields[5]:
                lat = float(fields[2][:2]) + float(fields[2][2:]) / 60.0
                if fields[3] == 'S': lat = -lat
                lon = float(fields[4][:3]) + float(fields[4][3:]) / 60.0
                if fields[5] == 'W': lon = -lon
            return {'hh': hh, 'mm': mm, 'ss': ss, 'lat': lat, 'lon': lon}
        return None

    def gk_projection(self, lat, lon):
        a   = 6378137.0
        f   = 1 / 298.25722
        b   = a * (1 - f)
        e2  = (a**2 - b**2) / a**2
        ep2 = (a**2 - b**2) / b**2
        lat_rad  = math.radians(lat)
        lon_rad  = math.radians(lon)
        huso     = int((lon + 180) / 6.0) + 1
        lon0_rad = math.radians(huso * 6 - 183)
        N = a / math.sqrt(1 - e2 * math.sin(lat_rad)**2)
        T = math.tan(lat_rad)**2
        C = ep2 * math.cos(lat_rad)**2
        A = math.cos(lat_rad) * (lon_rad - lon0_rad)
        M = a * (
            (1 - e2/4 - 3*e2**2/64 - 5*e2**3/256) * lat_rad
          - (3*e2/8 + 3*e2**2/32 + 45*e2**3/1024) * math.sin(2*lat_rad)
          + (15*e2**2/256 + 45*e2**3/1024) * math.sin(4*lat_rad)
          - (35*e2**3/3072) * math.sin(6*lat_rad)
        )
        x_pos = 0.9996 * N * (
            A + (1 - T + C) * A**3 / 6 +
            (5 - 18*T + T**2 + 72*C - 58*ep2) * A**5 / 120
        ) + 500000
        y_pos = 0.9996 * (
            M + N * math.tan(lat_rad) * (
                A**2 / 2 +
                (5 - T + 9*C + 4*C**2) * A**4 / 24 +
                (61 - 58*T + T**2 + 600*C - 330*ep2) * A**6 / 720
            )
        )
        return x_pos, y_pos


# ──────────────────────────────────────────────────────────────
#  GpsMock
# ──────────────────────────────────────────────────────────────
class GpsMock:
    def __init__(self, emap, speed=15):
        self.emap_points = emap.points if emap else [(446390, 4470855, 10)]
        self.speed = float(speed)

        self.running  = False
        self.thread   = None
        self.lock     = threading.Lock()

        self.current_idx      = 0
        self.direction        = 1   # 1 = CW, -1 = CCW
        self.direction_changed = False   # flag: la GUI lo lee y resetea el detector

        start_n, start_e, _ = self.emap_points[0]
        self.pos_x = float(start_e)
        self.pos_y = float(start_n)

        self.current_data = {
            'hh': 0, 'mm': 0, 'ss': 0,
            'lat': 40.386953, 'lon': -3.631661,
            'x': self.pos_x, 'y': self.pos_y,
            'speed': 0.0, 'angle': 0.0
        }

    def start(self):
        if self.running: return
        self.running = True
        self.thread  = threading.Thread(target=self.simulate, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread: self.thread.join()

    def get_data(self):
        with self.lock:
            return self.current_data.copy()

    def pop_direction_changed(self):
        """Devuelve True si el sentido cambió desde la última llamada y resetea el flag."""
        with self.lock:
            changed = self.direction_changed
            self.direction_changed = False
        return changed

    def simulate(self):
        dt         = 0.05
        num_points = len(self.emap_points)

        while self.running:
            target_n, target_e, _ = self.emap_points[self.current_idx]

            dx    = target_e - self.pos_x
            dy    = target_n - self.pos_y
            dist  = math.sqrt(dx**2 + dy**2)
            step  = self.speed * dt
            angle = math.degrees(math.atan2(dx, dy))

            if dist <= step:
                self.pos_x = float(target_e)
                self.pos_y = float(target_n)
                self.current_idx += self.direction

                if self.current_idx >= num_points:
                    print("--- VUELTA CW COMPLETADA: CAMBIANDO A CCW ---")
                    self.direction   = -1
                    self.current_idx = num_points - 1
                    with self.lock:
                        self.direction_changed = True
                elif self.current_idx < 0:
                    print("--- VUELTA CCW COMPLETADA: CAMBIANDO A CW ---")
                    self.direction   = 1
                    self.current_idx = 0
                    with self.lock:
                        self.direction_changed = True
            else:
                self.pos_x += (dx / dist) * step
                self.pos_y += (dy / dist) * step

            t        = time.localtime()
            # Conversión UTM -> lat/lon aproximada centrada en INSIA
            # Centro INSIA: UTM(446387, 4470898) <-> (40.386953, -3.631661)
            fake_lat = 40.386953 + (self.pos_y - 4470898) / 111111.0
            fake_lon = -3.631661 + (self.pos_x - 446387) / (111111.0 * math.cos(math.radians(40.386953)))

            with self.lock:
                self.current_data.update({
                    'x': self.pos_x, 'y': self.pos_y,
                    'lat': fake_lat, 'lon': fake_lon,
                    'speed': self.speed, 'angle': angle,
                    'hh': t.tm_hour, 'mm': t.tm_min, 'ss': t.tm_sec
                })
            time.sleep(dt)


# ──────────────────────────────────────────────────────────────
#  TileMap — fondo basado en tiles de OpenStreetMap (Mapnik estándar)
# ──────────────────────────────────────────────────────────────
class TileMap:
    TILE_SIZE = 256
    # OSM estándar — Mapnik (más colorido, con verdes/marrones marcados)
    URL_TEMPLATE = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"
    USER_AGENT   = "GPS-Practica3/1.0 (educational use)"

    def __init__(self, zoom, screen_w, screen_h, cache_dir=None):
        self.zoom     = zoom
        self.screen_w = screen_w
        self.screen_h = screen_h

        if cache_dir is None:
            cache_dir = os.path.join(
                os.path.expanduser("~"), ".cache", "gps_practica", "tiles"
            )
        self.cache_dir = cache_dir
        os.makedirs(self.cache_dir, exist_ok=True)

        # Tiles ya descargados: (z, x, y) -> PIL.Image
        self._tiles = {}
        # Tiles que se están descargando para no pedir dos veces
        self._pending = set()
        self._lock = threading.Lock()

        # Cola de descargas pendientes
        self._download_queue = Queue()
        self._worker = threading.Thread(target=self._download_worker, daemon=True)
        self._worker.start()

        # Imagen gris de relleno mientras llega un tile
        self._placeholder = Image.new(
            "RGB", (self.TILE_SIZE, self.TILE_SIZE), (220, 220, 220)
        )

    # ── Conversión Web Mercator: lat/lon → coordenadas de tile (float)
    def latlon_to_tile_xy(self, lat, lon):
        # Fórmula estándar del slippy map de OSM
        lat_rad = math.radians(lat)
        n = 2.0 ** self.zoom
        x = (lon + 180.0) / 360.0 * n
        y = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
        return x, y

    # ── Lectura desde caché en disco
    def _cache_path(self, z, x, y):
        return os.path.join(self.cache_dir, str(z), str(x), f"{y}.png")

    def _load_from_disk(self, z, x, y):
        path = self._cache_path(z, x, y)
        if os.path.isfile(path):
            try:
                return Image.open(path).convert("RGB")
            except Exception:
                return None
        return None

    # ── Hilo de descarga: procesa la cola sin bloquear la GUI
    def _download_worker(self):
        while True:
            try:
                z, x, y = self._download_queue.get(timeout=1.0)
            except Empty:
                continue

            # El tile puede haber sido servido desde disco mientras esperaba
            with self._lock:
                if (z, x, y) in self._tiles:
                    self._pending.discard((z, x, y))
                    continue

            img = self._load_from_disk(z, x, y)
            if img is None:
                img = self._fetch_tile(z, x, y)

            with self._lock:
                if img is not None:
                    self._tiles[(z, x, y)] = img
                self._pending.discard((z, x, y))

    def _fetch_tile(self, z, x, y):
        url = self.URL_TEMPLATE.format(z=z, x=x, y=y)
        req = urllib.request.Request(url, headers={"User-Agent": self.USER_AGENT})
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                data = resp.read()
        except (urllib.error.URLError, TimeoutError) as e:
            print(f"[TileMap] Error descargando {z}/{x}/{y}: {e}")
            return None

        try:
            img = Image.open(io.BytesIO(data)).convert("RGB")
        except Exception as e:
            print(f"[TileMap] Tile inválido {z}/{x}/{y}: {e}")
            return None

        # Guardar en caché de disco
        path = self._cache_path(z, x, y)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        try:
            with open(path, "wb") as f:
                f.write(data)
        except OSError as e:
            print(f"[TileMap] No se pudo cachear {path}: {e}")

        return img

    # ── Devuelve el tile si está disponible; si no, lo encola y devuelve placeholder
    def _get_tile(self, z, x, y):
        with self._lock:
            if (z, x, y) in self._tiles:
                return self._tiles[(z, x, y)]

        # Intentar disco de forma síncrona (rápido)
        img = self._load_from_disk(z, x, y)
        if img is not None:
            with self._lock:
                self._tiles[(z, x, y)] = img
            return img

        # No está: encolar descarga si no se ha pedido ya
        with self._lock:
            if (z, x, y) not in self._pending:
                self._pending.add((z, x, y))
                self._download_queue.put((z, x, y))

        return self._placeholder

    # ── Construye una imagen del tamaño de la pantalla centrada en (lat, lon)
    def render(self, lat, lon):
        # Centro en coordenadas de tile (con parte fraccionaria)
        tx_c, ty_c = self.latlon_to_tile_xy(lat, lon)

        # Píxel global del centro (dentro del plano de tiles del zoom actual)
        px_c = tx_c * self.TILE_SIZE
        py_c = ty_c * self.TILE_SIZE

        # Esquina superior-izquierda del canvas en píxeles globales
        px0 = px_c - self.screen_w / 2.0
        py0 = py_c - self.screen_h / 2.0

        # Rango de tiles que cubren el canvas
        tx_min = int(math.floor(px0 / self.TILE_SIZE))
        ty_min = int(math.floor(py0 / self.TILE_SIZE))
        tx_max = int(math.floor((px0 + self.screen_w) / self.TILE_SIZE))
        ty_max = int(math.floor((py0 + self.screen_h) / self.TILE_SIZE))

        # Lienzo destino
        canvas_img = Image.new("RGB", (self.screen_w, self.screen_h), (220, 220, 220))

        n_tiles = 2 ** self.zoom
        for tx in range(tx_min, tx_max + 1):
            for ty in range(ty_min, ty_max + 1):
                # Envolver horizontalmente, descartar Y fuera de rango
                if ty < 0 or ty >= n_tiles:
                    continue
                tx_wrapped = tx % n_tiles

                tile = self._get_tile(self.zoom, tx_wrapped, ty)
                # Posición del tile dentro del canvas
                dest_x = int(round(tx * self.TILE_SIZE - px0))
                dest_y = int(round(ty * self.TILE_SIZE - py0))
                canvas_img.paste(tile, (dest_x, dest_y))

        return canvas_img
    
    def set_zoom(self, zoom):
        with self._lock:
            self.zoom = zoom
            self._tiles.clear()  
            self._pending.clear()


# ──────────────────────────────────────────────────────────────
#  Constantes
# ──────────────────────────────────────────────────────────────
# SCREEN_WIDTH  = 800
# SCREEN_HEIGHT = 600

_tmp_root = tk.Tk()
SCREEN_WIDTH  = _tmp_root.winfo_screenwidth()
SCREEN_HEIGHT = _tmp_root.winfo_screenheight()
_tmp_root.destroy()

# ── Tiles de OpenStreetMap (Mapnik estándar)
# Zoom 17 ≈ 0.91 m/px en la latitud de INSIA (~40.39ºN).
# Da contexto urbano suficiente alrededor del recinto.
TILE_ZOOM = 17
# Distancia mínima en metros para regenerar el fondo (evita recomponer cada frame)
MAP_REFRESH_METERS = 2.0

SPEED_WIDGET_Y    = SCREEN_HEIGHT - 60
SPEED_WIDGET_X    = 10
SPEED_WIDGET_W    = SCREEN_WIDTH - 20
SPEED_WIDGET_H    = 46
SPEED_ZONE_MARGIN = 0.10

SIGNAL_SIZE = 90   # px × px


# ──────────────────────────────────────────────────────────────
#  GpsGui
# ──────────────────────────────────────────────────────────────
class GpsGui:
    KNOWN_LIMITS = [5, 10, 15, 18, 20]

    def __init__(self, root, gps_instance, emap=None):
        self.root = root
        self.gps  = gps_instance
        self.emap = emap

        self._last_idx          = None
        self._current_direction = None

        # DirectionDetector recibe la lista completa de puntos del mapa
        self.direction_detector = (
            DirectionDetector(emap.points) if emap else None
        )

        self.canvas = tk.Canvas(root, width=SCREEN_WIDTH, height=SCREEN_HEIGHT, bg='black')
        self.canvas.pack()

        # — Mapa de fondo basado en tiles de OSM
        self.tile_map = TileMap(TILE_ZOOM, SCREEN_WIDTH, SCREEN_HEIGHT)
        # Imagen inicial gris hasta que llegue el primer fix GPS
        self._bg_pil = Image.new("RGB", (SCREEN_WIDTH, SCREEN_HEIGHT), (220, 220, 220))
        self._bg_tk  = ImageTk.PhotoImage(self._bg_pil)
        self.map_id  = self.canvas.create_image(0, 0, image=self._bg_tk, anchor="nw")
        # Última posición usada para renderizar el fondo (para no recomponer cada frame)
        self._last_render_x = None
        self._last_render_y = None

        # — Flecha de orientación
        self.arrow_pil = Image.open("resources/arrow_64x64.png")
        self.arrow_tk  = ImageTk.PhotoImage(self.arrow_pil)
        self.arrow_id  = self.canvas.create_image(
            SCREEN_WIDTH // 2, SCREEN_HEIGHT // 2,
            image=self.arrow_tk, anchor="center"
        )

        # — Texto lat/lon 
        self.text_id = self.canvas.create_text(
            10, 10, anchor="nw",
            fill="white", font=("Monospace", 12, "bold")
        )

        # — Señal de velocidad
        self._signal_imgs = {}
        for lim in self.KNOWN_LIMITS:
            path = f"resources/senal_{lim}.png"
            try:
                pil = Image.open(path).convert("RGBA").resize(
                    (SIGNAL_SIZE, SIGNAL_SIZE), Image.LANCZOS
                )
                self._signal_imgs[lim] = ImageTk.PhotoImage(pil)
                print(f"[Señal] cargada: senal_{lim}.png")
            except FileNotFoundError:
                print(f"[Señal] no encontrada: {path}")

        self._blank_tk = self.make_blank()
        self.signal_id = self.canvas.create_image(
            SCREEN_WIDTH - SIGNAL_SIZE // 2 - 10,
            SIGNAL_SIZE // 2 + 10,
            anchor="center", image=self._blank_tk
        )

        # — Sentido de marcha
        self.dir_id = self.canvas.create_text(
            10, SCREEN_HEIGHT - 10,
            anchor="sw",
            fill="cyan", font=("Monospace", 12, "bold"), text=""
        )

        # — Botones de zoom
        self.zoom_label_id = self.canvas.create_text(
            SCREEN_WIDTH // 2, 10,
            anchor="n",
            fill="white", font=("Monospace", 11, "bold"),
            text=f"Zoom: {TILE_ZOOM}"
        )

        btn_frame = tk.Frame(root, bg="black")
        btn_frame.place(relx=1.0, rely=1.0, anchor="se")

        btn_minus = tk.Button(
            btn_frame, text="  −  ", font=("Monospace", 14, "bold"),
            bg="#333333", fg="white", relief="flat", activebackground="#555555",
            command=self.zoom_out
        )
        btn_minus.pack(side="left", padx=2)

        btn_plus = tk.Button(
            btn_frame, text="  +  ", font=("Monospace", 14, "bold"),
            bg="#333333", fg="white", relief="flat", activebackground="#555555",
            command=self.zoom_in
        )
        btn_plus.pack(side="left", padx=2)

        # — Velocidad actual
        self.speed_center_id = self.canvas.create_text(
            SCREEN_WIDTH // 2, SCREEN_HEIGHT - 50,
            text="-- km/h", fill="white",
            font=("Monospace", 30, "bold"), anchor="center"
        )

        self._track_points = [] 
        self.MAX_TRACK_POINTS = 2000
        self.track_id = self.canvas.create_line(0, 0, 0, 0, fill="red", width=3, smooth=True)

        self._prev_vmax = None
        self._prev_dir  = None


    @staticmethod
    def make_blank():
        return ImageTk.PhotoImage(
            Image.new("RGBA", (SIGNAL_SIZE, SIGNAL_SIZE), (0, 0, 0, 0))
        )

    def closest_limit(self, vmax_kmh):
        return min(self.KNOWN_LIMITS, key=lambda x: abs(x - vmax_kmh))

    @staticmethod
    def speed_color(speed_kmh, vmax_kmh):
        if speed_kmh < vmax_kmh * 0.90:
            return "green"
        elif speed_kmh <= vmax_kmh * 1.10:
            return "yellow"
        return "red"
    
    def zoom_in(self):
        if self.tile_map.zoom >= 19:
            return
        self.tile_map.set_zoom(self.tile_map.zoom + 1)
        self._last_render_x = None
        self._last_render_y = None
        self._redraw_arrow()
        self.canvas.itemconfig(self.zoom_label_id, text=f"Zoom: {self.tile_map.zoom}")

    def zoom_out(self):
        if self.tile_map.zoom <= 10:
            return
        self.tile_map.set_zoom(self.tile_map.zoom - 1)
        self._last_render_x = None
        self._last_render_y = None
        self._redraw_arrow()
        self.canvas.itemconfig(self.zoom_label_id, text=f"Zoom: {self.tile_map.zoom}")

    def _arrow_size_for_zoom(self):
        base_size = 64
        base_zoom = 17
        size = int(base_size * (2 ** (self.tile_map.zoom - base_zoom)))
        return max(16, min(size, 256))
    
    def _redraw_arrow(self):
        arrow_size = self._arrow_size_for_zoom()
        resized = self.arrow_pil.resize((arrow_size, arrow_size), Image.LANCZOS)
        angle = 0
        data = self.gps.get_data()
        if data.get('angle') is not None:
            angle = data['angle']
        rotated = resized.rotate(-angle, resample=Image.BICUBIC)
        self.arrow_tk = ImageTk.PhotoImage(rotated)
        self.canvas.itemconfig(self.arrow_id, image=self.arrow_tk)

    def _latlon_to_screen(self, lat, lon, center_lat, center_lon):
        zoom = self.tile_map.zoom
        n = 2.0 ** zoom

        def to_tile(la, lo):
            la_rad = math.radians(la)
            x = (lo + 180.0) / 360.0 * n
            y = (1.0 - math.asinh(math.tan(la_rad)) / math.pi) / 2.0 * n
            return x, y

        cx, cy = to_tile(center_lat, center_lon)
        px_c = cx * 256
        py_c = cy * 256

        tx, ty = to_tile(lat, lon)
        px = tx * 256
        py = ty * 256

        screen_x = px - px_c + SCREEN_WIDTH  / 2
        screen_y = py - py_c + SCREEN_HEIGHT / 2
        return screen_x, screen_y
    
    def _redraw_track(self, center_lat, center_lon):
        if len(self._track_points) < 2:
            self.canvas.coords(self.track_id, 0, 0, 0, 0)
            return

        coords = []
        for lat, lon in self._track_points:
            sx, sy = self._latlon_to_screen(lat, lon, center_lat, center_lon)
            coords.extend([sx, sy])

        self.canvas.coords(self.track_id, *coords)
        self.canvas.tag_raise(self.track_id)  
    
    def refresh(self):
        data = self.gps.get_data()

        if data['x'] is not None and data['y'] is not None:
            gps_x, gps_y = data['x'], data['y']
            speed_ms  = data['speed']
            speed_kmh = speed_ms * 3.6


            if data.get('direction_changed'):
                if self.direction_detector:
                    self.direction_detector.reset()
                self._last_idx = None
                self._current_direction = None
                print("Reset por cambio de sentido del GPS")

            # Texto lat/lon
            self.canvas.itemconfig(
                self.text_id,
                text=f"LAT: {data['lat']:.4f}\nLON: {data['lon']:.4f}",
                fill="white"
            )

            # Flecha rotada
            arrow_size = self._arrow_size_for_zoom()
            resized = self.arrow_pil.resize((arrow_size, arrow_size), Image.LANCZOS)
            rotated = resized.rotate(-data['angle'], resample=Image.BICUBIC)
            self.arrow_tk = ImageTk.PhotoImage(rotated)
            self.canvas.itemconfig(self.arrow_id, image=self.arrow_tk)

            # Posición del mapa: regenerar el fondo de tiles si nos hemos movido
            # lo suficiente respecto a la última composición
            need_render = (
                self._last_render_x is None or
                math.hypot(gps_x - self._last_render_x,
                           gps_y - self._last_render_y) >= MAP_REFRESH_METERS
            )
            if need_render and data['lat'] is not None and data['lon'] is not None:
                self._bg_pil = self.tile_map.render(data['lat'], data['lon'])
                self._bg_tk  = ImageTk.PhotoImage(self._bg_pil)
                self.canvas.itemconfig(self.map_id, image=self._bg_tk)
                # El fondo cubre toda la pantalla anclado en (0,0)
                self.canvas.coords(self.map_id, 0, 0)
                self._last_render_x = gps_x
                self._last_render_y = gps_y

            if data['lat'] is not None and data['lon'] is not None:
                self._track_points.append((data['lat'], data['lon']))
                if len(self._track_points) > self.MAX_TRACK_POINTS:
                    self._track_points.pop(0)
                self._redraw_track(data['lat'], data['lon'])
                self.canvas.tag_raise(self.arrow_id)

            if self.emap is not None:

                _, _, vmax, idx = self.emap.nearest_point(
                    gps_x, gps_y,
                    last_idx=self._last_idx,
                    direction=self._current_direction
                )
                self._last_idx = idx

                # Actualizar el detector de sentido con el nuevo ángulo y punto
                if self.direction_detector:
                    prev_dir = self.direction_detector.direction
                    self.direction_detector.update(idx, data['angle'])
                    new_dir  = self.direction_detector.direction

                    # Limpiar la ventana de búsqueda tras confirmar un cambio de sentido dinámico
                    if prev_dir is not None and new_dir != prev_dir:
                        self._last_idx = None
                        self._current_direction = None

                    self._current_direction = self.direction_detector.direction

                    dir_text = {
                        'CW':  '⟳ Horario',
                        'CCW': '⟲ Antihorario',
                        None:  ''
                    }.get(self._current_direction, '')

                    if dir_text != self._prev_dir:
                        self.canvas.itemconfig(self.dir_id, text=dir_text)
                        self._prev_dir = dir_text

                # Señal de velocidad
                limit = self.closest_limit(vmax)
                if limit != self._prev_vmax:
                    img = self._signal_imgs.get(limit, self._blank_tk)
                    self.canvas.itemconfig(self.signal_id, image=img)
                    self._prev_vmax = limit

                # Color velocidad central
                color = self.speed_color(speed_kmh, vmax)
                self.canvas.itemconfig(
                    self.speed_center_id,
                    text=f"{speed_kmh:.1f} km/h",
                    fill=color
                )

            else:
                self.canvas.itemconfig(self.signal_id, image=self._blank_tk)
                self.canvas.itemconfig(
                    self.speed_center_id,
                    text=f"{speed_kmh:.1f} km/h",
                    fill="white"
                )

        else:
            self.canvas.itemconfig(self.text_id, text="Waiting for GPS", fill="red")
            self.canvas.itemconfig(self.speed_center_id, text="-- km/h", fill="white")
            self.canvas.itemconfig(self.signal_id, image=self._blank_tk)

        self.root.after(33, self.refresh)


# ──────────────────────────────────────────────────────────────
#  main
# ──────────────────────────────────────────────────────────────
def main():
    port     = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    map_file = sys.argv[2] if len(sys.argv) > 2 else 'resources/Mapa_Electronico.txt'

    emap = None
    try:
        emap = ElectronicMap(map_file)
        print(f"Mapa cargado: {len(emap.points)} puntos desde '{map_file}'")
    except FileNotFoundError:
        print(f"Aviso: mapa '{map_file}' no encontrado. Widget de velocidad desactivado.")

    #gps = GPS(port, 57600)
    gps = GpsMock(emap, 4.9)

    root = tk.Tk()
    root.title("GPS — Práctica 4")

    root.attributes('-fullscreen', True)

    def toggle_fullscreen(e=None):
        root.attributes('-fullscreen', not root.attributes('-fullscreen'))

    def exit_fullscreen(e=None):
        root.attributes('-fullscreen', False)

    root.bind('<F11>', toggle_fullscreen)
    root.bind('<Escape>', exit_fullscreen)

    gui = GpsGui(root, gps, emap=emap)

    gui.canvas.bind('<F11>', toggle_fullscreen)
    gui.canvas.bind('<Escape>', exit_fullscreen)
    gui.canvas.focus_set()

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
