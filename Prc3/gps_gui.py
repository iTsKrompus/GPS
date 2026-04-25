import serial
import math
import sys
import threading
import tkinter as tk
from PIL import Image, ImageTk
import time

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


# ──────────────────────────────────────────────────────────────
#  DirectionDetector — detección estable del sentido de marcha
#
#  Lógica:
#  1. Mientras no hay sentido confirmado, acumula votos comparando
#     el ángulo del vehículo con la tangente local del mapa.
#     Necesita CONFIRM_VOTES consecutivos iguales para confirmarlo.
#
#  2. Una vez confirmado, el sentido queda BLOQUEADO y no cambia
#     por oscilaciones de ángulo en rectas o curvas.
#
#  3. Se puede forzar un reset externo llamando a reset(), que
#     desbloquea el detector para que detecte el nuevo sentido.
#     En uso real esto se haría cuando el vehículo se detiene;
#     en el mock se llama directamente al cambiar de vuelta.
# ──────────────────────────────────────────────────────────────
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
            # ── Vigilar si el vehículo empieza a ir en sentido contrario ──
            # Si hay CONFIRM_VOTES votos consecutivos del sentido opuesto
            # al bloqueado, se desbloquea y se confirma el nuevo sentido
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
            'lat': 40.4167, 'lon': -3.7033,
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
            fake_lat = 40.4167 + (self.pos_y - 4470855) / 111111.0
            fake_lon = -3.7033 + (self.pos_x - 446390) / (111111.0 * math.cos(math.radians(40.4167)))

            with self.lock:
                self.current_data.update({
                    'x': self.pos_x, 'y': self.pos_y,
                    'lat': fake_lat, 'lon': fake_lon,
                    'speed': self.speed, 'angle': angle,
                    'hh': t.tm_hour, 'mm': t.tm_min, 'ss': t.tm_sec
                })
            time.sleep(dt)


# ──────────────────────────────────────────────────────────────
#  Constantes
# ──────────────────────────────────────────────────────────────
SCREEN_WIDTH  = 800
SCREEN_HEIGHT = 600
SCALE_X       = 3.4
SCALE_Y       = 3.2
REF_UTM_X     = 446390
REF_UTM_Y     = 4470856
REF_PX_U      = 820
REF_PX_V      = 480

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

        # — Mapa de fondo —
        self.map_img = ImageTk.PhotoImage(Image.open("resources/insia_utm.png"))
        self.map_id  = self.canvas.create_image(0, 0, image=self.map_img, anchor="nw")

        # — Flecha de orientación —
        self.arrow_pil = Image.open("resources/arrow_64x64.png")
        self.arrow_tk  = ImageTk.PhotoImage(self.arrow_pil)
        self.arrow_id  = self.canvas.create_image(
            SCREEN_WIDTH // 2, SCREEN_HEIGHT // 2,
            image=self.arrow_tk, anchor="center"
        )

        # — Texto lat/lon (esquina superior izquierda) —
        self.text_id = self.canvas.create_text(
            10, 10, anchor="nw",
            fill="white", font=("Monospace", 12, "bold")
        )

        # — Señal de velocidad (esquina superior derecha) —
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

        self._blank_tk = self._make_blank()
        self.signal_id = self.canvas.create_image(
            SCREEN_WIDTH - SIGNAL_SIZE // 2 - 10,
            SIGNAL_SIZE // 2 + 10,
            anchor="center", image=self._blank_tk
        )

        # — Sentido de marcha (esquina inferior izquierda) —
        self.dir_id = self.canvas.create_text(
            10, SCREEN_HEIGHT - 10,
            anchor="sw",
            fill="cyan", font=("Monospace", 12, "bold"), text=""
        )

        # — Velocidad actual grande (centro inferior) —
        self.speed_center_id = self.canvas.create_text(
            SCREEN_WIDTH // 2, SCREEN_HEIGHT - 50,
            text="-- km/h", fill="white",
            font=("Monospace", 30, "bold"), anchor="center"
        )

        # Dirty-check
        self._prev_vmax = None
        self._prev_dir  = None

    @staticmethod
    def _make_blank():
        return ImageTk.PhotoImage(
            Image.new("RGBA", (SIGNAL_SIZE, SIGNAL_SIZE), (0, 0, 0, 0))
        )

    def _closest_limit(self, vmax_kmh):
        return min(self.KNOWN_LIMITS, key=lambda x: abs(x - vmax_kmh))

    @staticmethod
    def _speed_color(speed_kmh, vmax_kmh):
        if speed_kmh < vmax_kmh * 0.90:
            return "green"
        elif speed_kmh <= vmax_kmh * 1.10:
            return "yellow"
        return "red"

    def refresh(self):
        data = self.gps.get_data()

        if data['x'] is not None and data['y'] is not None:
            gps_x, gps_y = data['x'], data['y']
            speed_ms  = data['speed']
            speed_kmh = speed_ms * 3.6

            # Texto lat/lon
            self.canvas.itemconfig(
                self.text_id,
                text=f"LAT: {data['lat']:.4f}\nLON: {data['lon']:.4f}",
                fill="white"
            )

            # Flecha rotada
            rotated = self.arrow_pil.rotate(-data['angle'], resample=Image.BICUBIC)
            self.arrow_tk = ImageTk.PhotoImage(rotated)
            self.canvas.itemconfig(self.arrow_id, image=self.arrow_tk)

            # Posición del mapa
            u_gps = REF_PX_U + (gps_x - REF_UTM_X) * SCALE_X
            v_gps = REF_PX_V + (REF_UTM_Y - gps_y)  * SCALE_Y
            self.canvas.coords(
                self.map_id,
                (SCREEN_WIDTH  // 2) - u_gps,
                (SCREEN_HEIGHT // 2) - v_gps
            )

            if self.emap is not None:
                # Buscar punto más cercano con ventana dirigida por sentido
                _, _, vmax, idx = self.emap.nearest_point(
                    gps_x, gps_y,
                    last_idx=self._last_idx,
                    direction=self._current_direction
                )
                self._last_idx = idx

                # · Sentido de marcha — se pasa el ángulo del vehículo ·
                if self.direction_detector:
                    # En el mock: si el sentido de vuelta cambió, resetear el detector
                    if hasattr(self.gps, 'pop_direction_changed') and self.gps.pop_direction_changed():
                        self.direction_detector.reset()
                        self._last_idx          = None
                        self._current_direction = None

                    prev_dir = self.direction_detector.direction
                    self.direction_detector.update(idx, data['angle'])
                    new_dir  = self.direction_detector.direction

                    # Si el sentido cambió (en ruta o por reset del mock),
                    # limpiar la ventana de búsqueda para evitar puntos erróneos
                    if prev_dir is not None and new_dir != prev_dir:
                        self._last_idx          = None
                        self._current_direction = None

                    self._current_direction = new_dir
                    self._current_direction = self.direction_detector.direction

                    dir_text = {
                        'CW':  '⟳ Horario',
                        'CCW': '⟲ Antihorario',
                        None:  ''
                    }.get(self._current_direction, '')

                    if dir_text != self._prev_dir:
                        self.canvas.itemconfig(self.dir_id, text=dir_text)
                        self._prev_dir = dir_text

                # · Señal de velocidad ·
                limit = self._closest_limit(vmax)
                if limit != self._prev_vmax:
                    img = self._signal_imgs.get(limit, self._blank_tk)
                    self.canvas.itemconfig(self.signal_id, image=img)
                    self._prev_vmax = limit

                # · Color velocidad central ·
                color = self._speed_color(speed_kmh, vmax)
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
    gps = GpsMock(emap, 30)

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