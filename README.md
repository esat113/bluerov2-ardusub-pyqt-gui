# BlueROV2 ArduSub PyQt5 Control GUI

> **[TR]** BlueROV2 Heavy (Vectored 6DOF) ROV kontrol arayuzu - SITL Simulasyon ve gercek Pixhawk destegi  
> **[EN]** BlueROV2 Heavy (Vectored 6DOF) ROV control interface - SITL Simulation and real Pixhawk support

---

## Features / Ozellikler

- **ARM / DISARM** with force arm support and HEARTBEAT verification
- **Flight Mode Control** - MANUAL, STABILIZE, ALT_HOLD (Depth Hold), POSHOLD, SURFACE
- **6DOF Movement** - Forward/Back, Left/Right, Up/Down, Yaw, Pitch, Roll via RC Override
- **Keyboard Control** - WASD + QE + RF keys with press-and-hold
- **Depth Telemetry** - Real-time depth (meters), pressure (bar/atm) from `GLOBAL_POSITION_INT`
- **Depth Targeting** - Go to target depth using `SET_POSITION_TARGET_GLOBAL_INT` in ALT_HOLD mode
- **PWM Adjustment** - Configurable PWM and neutral values
- **MAVLink Log** - Live message log with timestamps
- **Dark Theme UI** - Modern dark interface

## Two Versions / Iki Surum

| | `pyqt_gui.py` (SITL) | `pyqt_gui_pixhawk.py` (Pixhawk) |
|---|---|---|
| Target | Gazebo + ArduSub SITL | Real Pixhawk CubeOrange+ |
| Connection | UDP (`udpin:127.0.0.1:14552`) | Serial (`/dev/ttyACM0`) or MAVProxy UDP |
| Baudrate | N/A | Selectable (115200, 57600, etc.) |
| Serial Detection | No | Auto-detect `/dev/ttyACM*`, `/dev/ttyUSB*` |
| Theme | Dark Gray + Cyan | Dark Navy + Red |

---

## Requirements / Gereksinimler

- Python 3.8+
- PyQt5
- pymavlink

```bash
pip3 install -r requirements.txt
```

---

## SITL Usage / SITL Kullanimi

For simulation with Gazebo and ArduSub SITL:

### 1. Start Gazebo Simulation

```bash
cd ~/bluerov2_gz
source ./setup.bash
gz sim -v 3 -r worlds/bluerov2_heavy_underwater.world
```

### 2. Start ArduSub SITL

```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduSub -f vectored_6dof --model=JSON -L RATBeach -w \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551 \
  --out=udp:127.0.0.1:14552 \
  --console
```

### 3. Start the GUI

```bash
python3 pyqt_gui.py
```

Click **Baglan** (Connect) and the GUI will listen on port 14552.

---

## Pixhawk Usage / Pixhawk Kullanimi

For real Pixhawk CubeOrange+ hardware:

### Option A: Direct Serial

```bash
python3 pyqt_gui_pixhawk.py
```

1. Select **"Seri Port (Dogrudan Pixhawk)"**
2. Pick the correct port (usually `/dev/ttyACM0`)
3. Set baudrate to **115200**
4. Click **Baglan**

### Option B: Via MAVProxy

```bash
# Terminal 1: Start MAVProxy
mavproxy.py --master=/dev/ttyACM0 --baudrate 115200 \
    --out udp:127.0.0.1:14553 \
    --out udp:<QGC_IP>:14550

# Terminal 2: Start GUI
python3 pyqt_gui_pixhawk.py
```

Select **"MAVProxy UDP"** and click **Baglan**.

---

## Keyboard Controls / Klavye Kontrolleri

| Key | Action | RC Channel |
|-----|--------|------------|
| `W` / `S` | Forward / Backward | CH5 |
| `A` / `D` | Lateral Left / Right | CH6 |
| `Q` / `E` | Yaw Left / Right | CH4 |
| `R` / `F` | Throttle Up / Down | CH3 |
| `SPACE` | Stop All Motors | All neutral |

Controls are **press-and-hold**: releasing the key returns the channel to neutral (1500).

---

## Depth Targeting / Derinlik Hedefi

The depth targeting system uses the official ArduSub method:

1. Enter target depth in meters (e.g., `2.5` for 2.5m below surface)
2. Set tolerance (default `0.3m`)
3. Click **"Hedefe In"** (Go to Depth)
4. The system will:
   - Switch to **ALT_HOLD** (Depth Hold) mode automatically
   - Send `SET_POSITION_TARGET_GLOBAL_INT` with negative altitude
   - Monitor `GLOBAL_POSITION_INT.relative_alt` for current depth
   - Report when target is reached (within tolerance)
   - Stay in ALT_HOLD to maintain depth

### How it Works (MAVLink)

```python
# Official ArduSub pattern from:
# https://www.ardusub.com/developers/pymavlink.html#set-target-depthattitude
master.mav.set_position_target_global_int_send(
    time_boot_ms,
    target_system, target_component,
    MAV_FRAME_GLOBAL_INT,
    type_mask=0b0000111111111001,  # only use Z (altitude)
    lat_int=0, lon_int=0,
    alt=-2.5,  # negative = below surface
    vx=0, vy=0, vz=0,
    afx=0, afy=0, afz=0,
    yaw=0, yaw_rate=0
)
```

### Pressure Calculation

```
P_total = P_atm + rho * g * depth
P_total = 1.01325 bar + 0.100553 bar/m * depth_m
```

Where `rho = 1025 kg/m^3` (seawater), `g = 9.81 m/s^2`.

---

## ArduSub Flight Modes / Ucus Modlari

| Mode | ID | Description |
|------|----|-------------|
| MANUAL | 19 | Full manual control, no stabilization |
| STABILIZE | 0 | Attitude stabilization, manual throttle |
| ALT_HOLD | 2 | Depth Hold - maintains current depth |
| POSHOLD | 16 | Position Hold (requires GPS/DVL) |
| ACRO | 1 | Acrobatic mode |
| SURFACE | 9 | Surface mode - ascend to surface |

---

## Project Structure / Proje Yapisi

```
.
├── pyqt_gui.py              # SITL version (Gazebo + ArduSub SITL)
├── pyqt_gui_pixhawk.py      # Pixhawk version (real hardware)
├── requirements.txt          # Python dependencies
└── README.md                 # This file
```

---

## References / Kaynaklar

- [ArduSub pymavlink Documentation](https://www.ardusub.com/developers/pymavlink.html)
- [ArduSub MAVLink Messages](https://ardupilot.org/sub/docs/ArduSub_MAVLink_Messages.html)
- [MAVLink Common Messages](https://mavlink.io/en/messages/common.html)
- [SET_POSITION_TARGET_GLOBAL_INT](https://mavlink.io/en/messages/common.html#SET_POSITION_TARGET_GLOBAL_INT)
- [GLOBAL_POSITION_INT](https://mavlink.io/en/messages/common.html#GLOBAL_POSITION_INT)
- [ArduSub SUB_MODE Enum](https://mavlink.io/en/messages/ardupilotmega.html#SUB_MODE)
- [bluerov2_gz Gazebo Plugin](https://github.com/Adlink-ROS/bluerov2_gz)

## License

MIT License - Feel free to use, modify, and distribute.
