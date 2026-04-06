import serial
import math
import sys
import threading
import tkinter as tk
from PIL import Image, ImageTk
import time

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
        # umbral para el filtro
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
    
        # Easting
        x_pos = 0.9996 * N * (
            A +
            (1 - T + C) * A**3 / 6 +
            (5 - 18 * T + T**2 + 72 * C - 58 * ep2) * A**5 / 120
        ) + 500000

        # Northing
        y_pos = 0.9996 * (
            M + N * math.tan(lat_rad) * (
                A**2 / 2 +
                (5 - T + 9 * C + 4 * C**2) * A**4 / 24 +
                (61 - 58 * T + T**2 + 600 * C - 330 * ep2) * A**6 / 720
            )
        )
        return x_pos, y_pos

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

# Tamaño ventana
SCREEN_WIDTH  = 800
SCREEN_HEIGHT = 600
# Escala de la imagen
SCALE_X = 3.4
SCALE_Y = 3.2
# Datos INSIA (Punto de referencia)
REF_UTM_X = 446390
REF_UTM_Y = 4470856
# Posicion insia pixeles
REF_PX_U = 820
REF_PX_V = 480
class GpsGui:
    def __init__(self, root, gps_instance):
        self.root = root
        self.gps = gps_instance
        self.canvas = tk.Canvas(root, width=SCREEN_WIDTH, height=SCREEN_HEIGHT, bg='black')
        self.canvas.pack()

        self.map_img = ImageTk.PhotoImage(Image.open("resources/insia_utm.png"))
        self.map_id = self.canvas.create_image(0, 0, image=self.map_img, anchor="nw")

        self.arrow_pil = Image.open("resources/arrow_64x64.png")
        self.arrow_tk = ImageTk.PhotoImage(self.arrow_pil)
        self.arrow_id = self.canvas.create_image(SCREEN_WIDTH // 2, SCREEN_HEIGHT // 2, image=self.arrow_tk, anchor="center")

        self.text_id = self.canvas.create_text(
            10, 10,
            anchor="nw",
            fill="white",
            font=("Monospace", 12, "bold")
        )

        self.speed_id = self.canvas.create_text(
            10, SCREEN_HEIGHT - 10,
            anchor="sw",
            fill="red",
            font=("Monospace", 16, "bold")
        )

    def refresh(self):
        data = self.gps.get_data()
        if(data['x'] is not None and data['y'] is not None):
            gps_x, gps_y = data['x'], data['y']

            self.canvas.itemconfig(self.text_id, text=f"LAT: {data['lat']:.4f}\nLON: {data['lon']:.4f}", fill="white")
            self.canvas.itemconfig(self.speed_id, text=f"SPEED: {(data['speed'] * (36 / 10)):.2f} km/h")

            # Rotation logic
            # Using -angle because PIL rotates counter-clockwise
            rotated = self.arrow_pil.rotate(-data['angle'], resample=Image.BICUBIC)
            self.arrow_tk = ImageTk.PhotoImage(rotated)
            self.canvas.itemconfig(self.arrow_id, image=self.arrow_tk)

            u_gps = REF_PX_U + (gps_x - REF_UTM_X) * SCALE_X
            v_gps = REF_PX_V + (REF_UTM_Y - gps_y) * SCALE_Y

            map_screen_x = (SCREEN_WIDTH // 2) - u_gps
            map_screen_y = (SCREEN_HEIGHT // 2) - v_gps

            self.canvas.coords(self.map_id, map_screen_x, map_screen_y)

        else:
            self.canvas.itemconfig(self.text_id, text="Waiting for GPS", fill="red")
            self.canvas.itemconfig(self.speed_id, text="")

        self.root.after(33, self.refresh)

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'

    gps = GPS(port, 9600)
    # gps = GpsMock()

    root = tk.Tk()
    root.title("GPS")

    gui = GpsGui(root, gps)
    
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

