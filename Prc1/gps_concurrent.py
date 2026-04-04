import serial
import math
import sys
import threading

class GPS:
    def __init__(self, port='/dev/ttyACM0', baudrate=9600):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.running = False
        self.thread = None
        self.lock = threading.Lock()
        self.current_data = {'hh': None, 'mm': None, 'ss': None, 'lat': None, 'lon': None, 'x': None, 'y': None}

    def start(self):
        if self.running:
            return
        
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.running = True
            self.thread = threading.Thread(target=self.read_loop, daemon=True)
            self.thread.start()
        except serial.SerialException as e:
            raise RuntimeError(f"Failed to open serial port: {e}")

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join()
        if self.ser:
            self.ser.close()

    def get_data(self):
        with self.lock:
            return self.current_data.copy()

    def read_loop(self):
        while self.running:
            try:
                line = self.ser.readline().decode('ascii', errors='replace').strip()
                if line:
                    data = self.parse_line(line)
                    if data:
                        if data['lat'] and data['lon']:
                            x, y = self.gk_projection(data['lat'], data['lon'])
                            
                            with self.lock:
                                self.current_data['hh'] = data['hh']
                                self.current_data['mm'] = data['mm']
                                self.current_data['ss'] = data['ss']
                                self.current_data['lat'] = data['lat']
                                self.current_data['lon'] = data['lon']
                                self.current_data['x'] = x
                                self.current_data['y'] = y
            except Exception as e:
                if self.running:
                    print(f"Error reading GPS: {e}")

    def parse_line(self, line):
        fields = line.split(',')
        if fields[0] == '$GPGGA' and len(fields) >= 10:
            print(line)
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

def main(port='/dev/ttyACM0', baudrate=9600):
    gps = GPS(port, baudrate)
    
    try:
        gps.start()
        print("GPS started. Press Ctrl+C to exit.")
        
        while True:
            data = gps.get_data()
            if data['lat'] and data['lon']:
                print(f"Time: {data['hh']}:{data['mm']}:{data['ss']}, x: {data['x']}, y: {data['y']}")
            threading.Event().wait(1)
            
    except KeyboardInterrupt:
        print("\nStopping GPS...")
    finally:
        gps.stop()

if __name__ == "__main__":
    device_port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    main(device_port)

