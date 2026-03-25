#!/usr/bin/env python3
"""
ROV Control GUI - PyQt5
Vectored 6DOF - ArduSub SITL / Pixhawk
ArduSub pymavlink dokümantasyonuna tam uyumlu

Referans:
  https://www.ardusub.com/developers/pymavlink.html
  https://mavlink.io/en/messages/ardupilotmega.html#SUB_MODE

ArduSub Mod Numaraları (SUB_MODE enum):
  STABILIZE = 0
  ACRO      = 1
  ALT_HOLD  = 2   (Depth Hold)
  AUTO      = 3
  GUIDED    = 4
  CIRCLE    = 7
  SURFACE   = 9
  POSHOLD   = 16
  MANUAL    = 19

Kullanım (SITL):
1. Gazebo simülasyonunu başlat:
   cd ~/bluerov2_gz && source ./setup.bash
   gz sim -v 3 -r worlds/bluerov2_heavy_underwater.world

2. ArduSub SITL başlat:
   cd ~/ardupilot
   Tools/autotest/sim_vehicle.py -v ArduSub -f vectored_6dof --model=JSON -L RATBeach -w \\
     --out=udp:127.0.0.1:14550 \\
     --out=udp:127.0.0.1:14551 \\
     --out=udp:127.0.0.1:14552 \\
     --console

3. GUI başlat (14552 portunu dinler):
   python3 pyqt_gui.py

Kullanım (Gerçek Pixhawk):
1. MAVProxy başlat:
   mavproxy.py --master=/dev/ttyACM0 --baudrate 115200 \\
       --out udp:127.0.0.1:14552

2. GUI başlat:
   python3 pyqt_gui.py
"""

import sys
import time
import math
import threading
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QPushButton, QLabel, QLineEdit, QGroupBox,
    QComboBox, QMessageBox, QFrame, QTextEdit, QProgressBar
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QPalette, QColor

try:
    from pymavlink import mavutil
except ImportError:
    print("pymavlink kurulu değil! pip3 install pymavlink")
    sys.exit(1)

# ─── Bağlantı ayarları ─────────────────────────────────────
# SITL: sim_vehicle.py --out=udp:127.0.0.1:14552 portunu dinle
# Gerçek Pixhawk: MAVProxy --out udp:127.0.0.1:14552
DEFAULT_CONNECTION = 'udpin:127.0.0.1:14552'

# ─── ArduSub Mod Tanımları (SUB_MODE enum) ─────────────────
# https://mavlink.io/en/messages/ardupilotmega.html#SUB_MODE
ARDUSUB_MODES = {
    'MANUAL':    19,
    'STABILIZE':  0,
    'ALT_HOLD':   2,   # Depth Hold
    'POSHOLD':   16,
    'ACRO':       1,
    'SURFACE':    9,
}

# Ters mapping: mode_id -> mode_name
ARDUSUB_MODE_NAMES = {v: k for k, v in ARDUSUB_MODES.items()}

# ─── RC Kanal Mapping ──────────────────────────────────────
# https://www.ardusub.com/developers/rc-input-and-output.html
RC_CHANNELS = {
    'pitch': 0,       # CH1
    'roll': 1,        # CH2
    'throttle': 2,    # CH3
    'yaw': 3,         # CH4
    'forward': 4,     # CH5
    'lateral': 5,     # CH6
    'camera_pan': 6,  # CH7
    'camera_tilt': 7  # CH8
}


class SignalEmitter(QObject):
    """Thread-safe Qt sinyal gönderici"""
    status_update = pyqtSignal(bool, bool, str)   # connected, armed, mode
    mode_result = pyqtSignal(bool, str)            # success, message
    arm_result = pyqtSignal(bool, str)             # success, message
    log_message = pyqtSignal(str)                  # log string
    depth_update = pyqtSignal(float, float)        # depth_m, pressure_bar
    depth_target_reached = pyqtSignal(float)       # actual depth when reached


class ROVController:
    """
    ArduSub MAVLink kontrol sınıfı

    Tüm iletişim tek bir thread (_comm_loop) üzerinden yürür.
    Bu sayede pymavlink recv_match/send çakışması olmaz.
    
    Mod değiştirme ve arm/disarm komutları gönderildikten sonra
    HEARTBEAT mesajından doğrulama yapılır, gerekirse otomatik
    yeniden gönderilir (ArduSub dokümantasyonundaki pattern).
    """
    
    # Deniz suyu basınç sabitleri
    P_ATM_BAR = 1.01325          # 1 atm in bar
    RHO_G_BAR_PER_M = 0.100553  # ρ*g for seawater ≈ 1025*9.81 Pa/m → bar/m

    def __init__(self, connection_string=None):
        self.connection_string = connection_string or DEFAULT_CONNECTION
        self.master = None
        self.connected = False
        self.armed = False
        self.current_mode = ""
        self.current_mode_id = -1
        self.pwm_values = [1500] * 8
        self.running = False
        self.signals = SignalEmitter()
        self.boot_time = 0.0
        
        # Depth telemetri (GLOBAL_POSITION_INT.relative_alt)
        self.depth_m = 0.0
        self.pressure_bar = self.P_ATM_BAR
        
        # Depth hedef sistemi
        self._depth_target = None       # Hedef derinlik (negatif metre, None=yok)
        self._depth_tolerance = 0.3     # Hedefe varma toleransı (metre)
        self._depth_target_active = False
        self._depth_target_send_time = 0.0
        
        # Pending komutlar (retry mekanizması)
        self._pending_mode = None       # Hedef mod adı
        self._pending_mode_id = None    # Hedef mod numarası
        self._pending_mode_time = 0     # İlk gönderim zamanı
        self._pending_mode_retry = 0    # Son retry zamanı
        
        self._pending_arm = None        # True=arm, False=disarm, None=yok
        self._pending_arm_time = 0
        self._pending_arm_retry = 0
        
        self._lock = threading.Lock()
        
    def connect(self, connection_string=None):
        """MAVLink bağlantısı kur"""
        if connection_string:
            self.connection_string = connection_string
        try:
            self.master = mavutil.mavlink_connection(self.connection_string)
            self.boot_time = time.time()
            # https://www.ardusub.com/developers/pymavlink.html
            # "Wait a heartbeat before sending commands"
            self.master.wait_heartbeat(timeout=10)
            self.connected = True
            
            self.signals.log_message.emit(
                f"Bağlandı - System:{self.master.target_system} "
                f"Component:{self.master.target_component}"
            )
            
            # Mevcut modu oku
            hb = self.master.messages.get('HEARTBEAT')
            if hb:
                self.current_mode_id = hb.custom_mode
                self.current_mode = ARDUSUB_MODE_NAMES.get(
                    hb.custom_mode, f"UNKNOWN({hb.custom_mode})"
                )
                self.armed = bool(
                    hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            
            # Tek iletişim thread'i başlat
            self.running = True
            self._comm_thread = threading.Thread(
                target=self._comm_loop, daemon=True
            )
            self._comm_thread.start()
            
            return True, (
                f"Bağlandı (SYS:{self.master.target_system}) "
                f"Mod:{self.current_mode}"
            )
        except Exception as e:
            return False, str(e)
    
    def disconnect(self):
        """Bağlantıyı güvenli şekilde kes"""
        self.running = False
        self.connected = False
        time.sleep(0.1)
        
        if self.master:
            # Son olarak tüm kanalları neutral yap
            try:
                neutral = [1500] * 8 + [65535] * 10  # 18 kanal
                for _ in range(5):
                    self.master.mav.rc_channels_override_send(
                        self.master.target_system,
                        self.master.target_component,
                        *neutral
                    )
                    time.sleep(0.05)
            except:
                pass
            self.master.close()
            self.master = None
        
        self._pending_mode = None
        self._pending_arm = None
    
    def arm(self):
        """
        ARM komutu gönder
        https://www.ardusub.com/developers/pymavlink.html#armdisarm-the-vehicle
        """
        if not self.connected or not self.master:
            return False
        
        # MAV_CMD_COMPONENT_ARM_DISARM
        # param1=1 (arm), param2=21196 (force arm)
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,      # confirmation
            1,      # param1: 1=arm
            21196,  # param2: force arm
            0, 0, 0, 0, 0
        )
        
        self._pending_arm = True
        self._pending_arm_time = time.time()
        self._pending_arm_retry = time.time()
        self.signals.log_message.emit("ARM komutu gönderildi...")
        return True
    
    def disarm(self):
        """
        DISARM komutu gönder
        https://www.ardusub.com/developers/pymavlink.html#armdisarm-the-vehicle
        """
        if not self.connected or not self.master:
            return False
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,      # confirmation
            0,      # param1: 0=disarm
            21196,  # param2: force disarm
            0, 0, 0, 0, 0
        )
        
        self._pending_arm = False
        self._pending_arm_time = time.time()
        self._pending_arm_retry = time.time()
        self.signals.log_message.emit("DISARM komutu gönderildi...")
        return True
    
    def set_mode(self, mode_name):
        """
        ArduSub mod değiştirme - dokümantasyona tam uygun
        https://www.ardusub.com/developers/pymavlink.html#change-flight-mode
        
        set_mode_send ile MAV_MODE_FLAG_CUSTOM_MODE_ENABLED kullanılır.
        Doğrulama HEARTBEAT.custom_mode üzerinden yapılır.
        Başarısız olursa otomatik retry edilir.
        """
        if not self.connected or not self.master:
            self.signals.mode_result.emit(False, "Bağlantı yok")
            return False
        
        # Mod adını doğrula - önce kendi tablomuza bak
        if mode_name in ARDUSUB_MODES:
            mode_id = ARDUSUB_MODES[mode_name]
        else:
            # pymavlink mode_mapping'den dene
            try:
                mode_mapping = self.master.mode_mapping()
                if mode_name not in mode_mapping:
                    available = list(ARDUSUB_MODES.keys())
                    self.signals.mode_result.emit(
                        False,
                        f"Geçersiz mod: {mode_name}\nGeçerli: {available}"
                    )
                    return False
                mode_id = mode_mapping[mode_name]
            except Exception as e:
                self.signals.mode_result.emit(False, f"Hata: {e}")
                return False
        
        # ArduSub docs: set_mode_send
        # https://www.ardusub.com/developers/pymavlink.html#change-flight-mode
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )
        
        # Pending ayarla - comm_loop doğrulayıp retry edecek
        self._pending_mode = mode_name
        self._pending_mode_id = mode_id
        self._pending_mode_time = time.time()
        self._pending_mode_retry = time.time()
        
        self.signals.log_message.emit(
            f"Mod değiştirme komutu: {mode_name} (ID:{mode_id})"
        )
        return True
    
    def set_channel(self, channel_name, pwm_value):
        """Kanal PWM değerini ayarla"""
        if channel_name in RC_CHANNELS:
            with self._lock:
                self.pwm_values[RC_CHANNELS[channel_name]] = pwm_value
    
    def stop_all(self):
        """Tüm kanalları neutral (1500) yap"""
        with self._lock:
            self.pwm_values = [1500] * 8
    
    def set_target_depth(self, depth_m, tolerance=0.3):
        """
        Derinlik hedefi ver - ArduSub resmi dokümantasyonu:
        https://www.ardusub.com/developers/pymavlink.html#set-target-depthattitude

        ALT_HOLD modunda SET_POSITION_TARGET_GLOBAL_INT kullanılır.
        depth_m: pozitif değer (ör. 2.5 = 2.5m derinde)
        Dahili olarak negatif altitude'a çevrilir (-2.5).
        """
        if not self.connected or not self.master:
            self.signals.log_message.emit("Depth hedef: bağlantı yok")
            return False
        
        alt_target = -abs(depth_m)
        self._depth_target = alt_target
        self._depth_tolerance = tolerance
        self._depth_target_active = True
        self._depth_target_send_time = 0.0
        
        if self.current_mode_id != ARDUSUB_MODES['ALT_HOLD']:
            self.set_mode('ALT_HOLD')
            self.signals.log_message.emit(
                f"Depth hedef: ALT_HOLD moduna geçiliyor, hedef={depth_m:.1f}m"
            )
        else:
            self.signals.log_message.emit(
                f"Depth hedef: {depth_m:.1f}m (alt={alt_target:.1f})"
            )
        
        return True
    
    def cancel_depth_target(self):
        """Derinlik hedefini iptal et"""
        self._depth_target = None
        self._depth_target_active = False
        self.signals.log_message.emit("Depth hedef iptal edildi")
    
    def _send_depth_target(self):
        """
        SET_POSITION_TARGET_GLOBAL_INT ile depth hedefi gönder.
        Resmi ArduSub örneğinden birebir alınmıştır.
        https://www.ardusub.com/developers/pymavlink.html#set-target-depthattitude
        """
        self.master.mav.set_position_target_global_int_send(
            int(1e3 * (time.time() - self.boot_time)),
            self.master.target_system,
            self.master.target_component,
            coordinate_frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            type_mask=(
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
            ),
            lat_int=0, lon_int=0, alt=self._depth_target,
            vx=0, vy=0, vz=0,
            afx=0, afy=0, afz=0, yaw=0, yaw_rate=0
        )
    
    def _comm_loop(self):
        """
        Tek iletişim thread'i - heartbeat, RC override ve mesaj işleme.
        
        ArduSub dokümantasyonu gereği:
        - GCS heartbeat 1Hz gönderilmeli (failsafe tetiklememek için)
        - RC override ~20Hz gönderilmeli
        - Gelen HEARTBEAT'ten mod/arm durumu okunmalı
        - COMMAND_ACK ile komut sonuçları takip edilmeli
        """
        last_hb_send = 0.0
        last_rc_send = 0.0
        last_depth_send = 0.0
        
        while self.running and self.master:
            now = time.time()
            
            try:
                # ── GCS Heartbeat gönder (1Hz) ──────────────────
                # ArduSub: "All system components that communicate via
                # MAVLink are expected to send a HEARTBEAT message at a
                # constant rate of at least 1 Hz"
                if now - last_hb_send >= 1.0:
                    self.master.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0, 0
                    )
                    last_hb_send = now
                
                # ── RC Override gönder (20Hz) ────────────────────
                # https://www.ardusub.com/developers/pymavlink.html#send-rc-joystick
                # MAVLink 2: 18 kanal, kullanılmayanlar 65535
                if now - last_rc_send >= 0.05:
                    with self._lock:
                        vals = self.pwm_values.copy()
                    
                    # 8 aktif kanal + 10 unused (65535)
                    rc_all = vals + [65535] * 10
                    
                    self.master.mav.rc_channels_override_send(
                        self.master.target_system,
                        self.master.target_component,
                        *rc_all
                    )
                    last_rc_send = now
                
                # ── Depth hedef gönder (1Hz) ───────────────────
                # ALT_HOLD modunda SET_POSITION_TARGET_GLOBAL_INT
                if (self._depth_target_active
                        and self._depth_target is not None
                        and self.current_mode_id == ARDUSUB_MODES['ALT_HOLD']
                        and now - last_depth_send >= 1.0):
                    self._send_depth_target()
                    last_depth_send = now
                
                # ── Pending mod retry (her 1 saniye) ─────────────
                # ArduSub depth hold pattern:
                # while not master.wait_heartbeat().custom_mode == mode_id:
                #     master.set_mode(mode_id)
                if (self._pending_mode is not None
                        and now - self._pending_mode_time < 5.0
                        and now - self._pending_mode_retry >= 1.0):
                    self.master.mav.set_mode_send(
                        self.master.target_system,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                        self._pending_mode_id
                    )
                    self._pending_mode_retry = now
                    self.signals.log_message.emit(
                        f"Mod retry: {self._pending_mode}"
                    )
                
                # Pending mod timeout (5 saniye)
                if (self._pending_mode is not None
                        and now - self._pending_mode_time >= 5.0):
                    self.signals.mode_result.emit(
                        False,
                        f"Timeout: {self._pending_mode} moda geçilemedi"
                    )
                    self.signals.log_message.emit(
                        f"Mod timeout: {self._pending_mode}"
                    )
                    self._pending_mode = None
                
                # ── Pending arm retry (her 1 saniye) ─────────────
                if (self._pending_arm is not None
                        and now - self._pending_arm_time < 5.0
                        and now - self._pending_arm_retry >= 1.0):
                    param1 = 1 if self._pending_arm else 0
                    self.master.mav.command_long_send(
                        self.master.target_system,
                        self.master.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        0, param1, 21196, 0, 0, 0, 0, 0
                    )
                    self._pending_arm_retry = now
                    action = "ARM" if self._pending_arm else "DISARM"
                    self.signals.log_message.emit(f"{action} retry...")
                
                # Pending arm timeout
                if (self._pending_arm is not None
                        and now - self._pending_arm_time >= 5.0):
                    action = "ARM" if self._pending_arm else "DISARM"
                    self.signals.arm_result.emit(
                        False, f"Timeout: {action} başarısız"
                    )
                    self.signals.log_message.emit(f"{action} timeout")
                    self._pending_arm = None
                
                # ── Gelen mesajları işle ─────────────────────────
                while True:
                    msg = self.master.recv_match(blocking=False)
                    if msg is None:
                        break
                    
                    msg_type = msg.get_type()
                    
                    # ── HEARTBEAT: gerçek mod/arm durumu ─────────
                    if msg_type == 'HEARTBEAT':
                        # MAVProxy kendi GCS heartbeat'ini de aynı
                        # UDP hattından gönderiyor (type=GCS, custom_mode=0).
                        # Bunu STABILIZE(ID:0) olarak yanlış okuyorduk.
                        #
                        # Çözüm: SADECE autopilot tipindeki heartbeat'leri
                        # işle. GCS (type=6) ve diğerlerini yok say.
                        # ArduSub autopilot type: MAV_TYPE_SUBMARINE (12)
                        # veya genel: MAV_AUTOPILOT_INVALID olmayan herhangi
                        # bir autopilot tipi.
                        is_autopilot = (
                            msg.type != mavutil.mavlink.MAV_TYPE_GCS
                            and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                        )
                        if is_autopilot:
                            self._process_heartbeat(msg, now)
                    
                    # ── GLOBAL_POSITION_INT: derinlik telemetrisi ──
                    elif msg_type == 'GLOBAL_POSITION_INT':
                        self._process_global_position(msg)
                    
                    # ── COMMAND_ACK: komut sonuçları ─────────────
                    elif msg_type == 'COMMAND_ACK':
                        self._process_command_ack(msg)
                
            except Exception as e:
                self.signals.log_message.emit(f"Comm hata: {e}")
            
            time.sleep(0.01)  # ~100Hz döngü
    
    def _process_heartbeat(self, msg, now):
        """
        Autopilot HEARTBEAT işle - mod ve arm durumu güncelle.
        
        ArduSub dokümantasyonu:
        - custom_mode: SUB_MODE enum değeri
        - base_mode & MAV_MODE_FLAG_SAFETY_ARMED: arm durumu
        """
        # Arm durumu
        new_armed = bool(
            msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )
        
        # Mod
        new_mode_id = msg.custom_mode
        new_mode_name = ARDUSUB_MODE_NAMES.get(
            new_mode_id, f"UNKNOWN({new_mode_id})"
        )
        
        # Pending arm kontrolü
        if self._pending_arm is not None:
            if self._pending_arm and new_armed:
                # ARM başarılı
                self._pending_arm = None
                self.signals.arm_result.emit(True, "ARMED")
                self.signals.log_message.emit("ARM doğrulandı (HEARTBEAT)")
            elif not self._pending_arm and not new_armed:
                # DISARM başarılı
                self._pending_arm = None
                self.signals.arm_result.emit(True, "DISARMED")
                self.signals.log_message.emit("DISARM doğrulandı (HEARTBEAT)")
        
        # Pending mod kontrolü
        # ArduSub pattern: heartbeat.custom_mode == target_mode_id
        if self._pending_mode is not None:
            if new_mode_id == self._pending_mode_id:
                # Mod değişikliği başarılı!
                confirmed_mode = self._pending_mode
                self._pending_mode = None
                self.signals.mode_result.emit(True, confirmed_mode)
                self.signals.log_message.emit(
                    f"Mod doğrulandı (HEARTBEAT): {confirmed_mode}"
                )
        
        # State güncelle
        mode_changed = (new_mode_id != self.current_mode_id)
        arm_changed = (new_armed != self.armed)
        
        self.armed = new_armed
        self.current_mode_id = new_mode_id
        self.current_mode = new_mode_name
        
        # UI güncelle
        self.signals.status_update.emit(True, new_armed, new_mode_name)
        
        if mode_changed:
            self.signals.log_message.emit(
                f"Mod değişti: {new_mode_name} (ID:{new_mode_id})"
            )
        if arm_changed:
            state = "ARMED" if new_armed else "DISARMED"
            self.signals.log_message.emit(f"Arm durumu: {state}")
    
    def _process_global_position(self, msg):
        """
        GLOBAL_POSITION_INT mesajını işle - derinlik ve basınç.
        
        relative_alt: mm cinsinden, su seviyesinin altında negatif
        Ör: -2000 = 2m derinde
        """
        relative_alt_mm = msg.relative_alt
        self.depth_m = abs(relative_alt_mm / 1000.0)
        self.pressure_bar = self.P_ATM_BAR + self.RHO_G_BAR_PER_M * self.depth_m
        
        self.signals.depth_update.emit(self.depth_m, self.pressure_bar)
        
        # Depth hedef kontrolü
        if self._depth_target_active and self._depth_target is not None:
            target_depth_m = abs(self._depth_target)
            error = abs(self.depth_m - target_depth_m)
            if error <= self._depth_tolerance:
                self._depth_target_active = False
                self.signals.depth_target_reached.emit(self.depth_m)
                self.signals.log_message.emit(
                    f"Depth hedefe ulaşıldı: {self.depth_m:.2f}m "
                    f"(hedef: {target_depth_m:.1f}m, hata: {error:.2f}m) "
                    f"- ALT_HOLD'da kalınıyor"
                )
    
    def _process_command_ack(self, msg):
        """
        COMMAND_ACK mesajını işle.
        
        ArduSub docs: set_mode sonrası COMMAND_ACK beklenir
        command == MAV_CMD_DO_SET_MODE
        result == MAV_RESULT_ACCEPTED ise başarılı
        """
        cmd = msg.command
        result = msg.result
        
        try:
            result_desc = mavutil.mavlink.enums['MAV_RESULT'][result].description
        except (KeyError, AttributeError):
            result_desc = f"result={result}"
        
        # Mod değiştirme ACK
        if cmd == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
            if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                self.signals.log_message.emit(
                    f"SET_MODE ACK: {result_desc}"
                )
                # Heartbeat doğrulamasını bekle, pending temizleme
            else:
                # Mod değişikliği reddedildi
                failed_mode = self._pending_mode or "?"
                self._pending_mode = None
                self.signals.mode_result.emit(
                    False, f"{failed_mode}: {result_desc}"
                )
                self.signals.log_message.emit(
                    f"SET_MODE REDDEDILDI: {result_desc}"
                )
        
        # Arm/Disarm ACK
        elif cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                self.signals.log_message.emit(
                    f"ARM/DISARM ACK: {result_desc}"
                )
                # Heartbeat doğrulamasını bekle
            else:
                action = "ARM" if self._pending_arm else "DISARM"
                self._pending_arm = None
                self.signals.arm_result.emit(
                    False, f"{action}: {result_desc}"
                )
                self.signals.log_message.emit(
                    f"ARM/DISARM REDDEDILDI: {result_desc}"
                )


class ControlButton(QPushButton):
    """Basılı tutulduğunda aktif olan kontrol butonu"""
    
    def __init__(self, text, channel, direction, controller, parent=None):
        super().__init__(text, parent)
        self.channel = channel
        self.direction = direction
        self.controller = controller
        self.pwm_value = 1700
        self.neutral = 1500
        
        self.setMinimumSize(80, 60)
        self.setFont(QFont('Arial', 10, QFont.Bold))
        
    def set_pwm_values(self, pwm, neutral):
        self.pwm_value = pwm
        self.neutral = neutral
        
    def mousePressEvent(self, event):
        super().mousePressEvent(event)
        if self.direction == 'positive':
            pwm = self.pwm_value
        else:
            pwm = self.neutral - (self.pwm_value - self.neutral)
        self.controller.set_channel(self.channel, pwm)
        
    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        self.controller.set_channel(self.channel, self.neutral)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.controller = ROVController()
        self.control_buttons = []
        self.active_keys = set()
        
        self.init_ui()
        self.setup_keyboard()
        self.connect_signals()
        
    def connect_signals(self):
        """Controller sinyallerini GUI slotlarına bağla"""
        self.controller.signals.status_update.connect(self._on_status_update)
        self.controller.signals.mode_result.connect(self._on_mode_result)
        self.controller.signals.arm_result.connect(self._on_arm_result)
        self.controller.signals.log_message.connect(self._on_log)
        self.controller.signals.depth_update.connect(self._on_depth_update)
        self.controller.signals.depth_target_reached.connect(self._on_depth_reached)
        
    def init_ui(self):
        self.setWindowTitle("ROV Control - Vectored 6DOF (ArduSub SITL/Pixhawk)")
        self.setMinimumSize(950, 900)
        self.setStyleSheet("""
            QMainWindow { background-color: #2b2b2b; }
            QGroupBox { 
                color: #00d4ff; 
                font-weight: bold; 
                border: 1px solid #444;
                border-radius: 5px;
                margin-top: 10px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
            QLabel { color: white; }
            QLineEdit { 
                background: #3a3a3a; 
                color: white; 
                border: 1px solid #555;
                border-radius: 3px;
                padding: 5px;
            }
            QTextEdit {
                background: #1a1a1a;
                color: #aaa;
                border: 1px solid #333;
                font-family: monospace;
                font-size: 11px;
            }
            QPushButton {
                background: #3a3a3a;
                color: white;
                border: 1px solid #555;
                border-radius: 5px;
                padding: 8px 16px;
                font-weight: bold;
            }
            QPushButton:hover { background: #4a4a4a; }
            QPushButton:pressed { background: #5a5a5a; }
        """)
        
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setSpacing(8)
        
        # === BAĞLANTI ===
        conn_group = QGroupBox("Bağlantı")
        conn_layout = QHBoxLayout(conn_group)
        
        self.conn_label = QLabel("● Bağlı Değil")
        self.conn_label.setStyleSheet("color: red; font-size: 14px; font-weight: bold;")
        conn_layout.addWidget(self.conn_label)
        
        conn_layout.addWidget(QLabel("Adres:"))
        self.conn_input = QLineEdit(DEFAULT_CONNECTION)
        self.conn_input.setMinimumWidth(220)
        self.conn_input.setToolTip(
            "SITL: udpin:127.0.0.1:14552\n"
            "Gerçek Pixhawk (MAVProxy): udpin:127.0.0.1:14553\n"
            "Doğrudan seri: /dev/ttyACM0"
        )
        conn_layout.addWidget(self.conn_input)
        
        self.btn_connect = QPushButton("Bağlan")
        self.btn_connect.setStyleSheet("background: #4CAF50;")
        self.btn_connect.clicked.connect(self.on_connect)
        conn_layout.addWidget(self.btn_connect)
        
        self.btn_disconnect = QPushButton("Bağlantıyı Kes")
        self.btn_disconnect.setStyleSheet("background: #f44336;")
        self.btn_disconnect.setEnabled(False)
        self.btn_disconnect.clicked.connect(self.on_disconnect)
        conn_layout.addWidget(self.btn_disconnect)
        
        conn_layout.addStretch()
        layout.addWidget(conn_group)
        
        # === ARM KONTROLÜ ===
        arm_group = QGroupBox("Arm Kontrolü")
        arm_layout = QHBoxLayout(arm_group)
        
        self.arm_label = QLabel("● DISARMED")
        self.arm_label.setStyleSheet("color: orange; font-size: 16px; font-weight: bold;")
        arm_layout.addWidget(self.arm_label)
        
        self.btn_arm = QPushButton("ARM")
        self.btn_arm.setStyleSheet("background: #4CAF50; font-size: 14px;")
        self.btn_arm.setMinimumWidth(100)
        self.btn_arm.setEnabled(False)
        self.btn_arm.clicked.connect(self.on_arm)
        arm_layout.addWidget(self.btn_arm)
        
        self.btn_disarm = QPushButton("DISARM")
        self.btn_disarm.setStyleSheet("background: #f44336; font-size: 14px;")
        self.btn_disarm.setMinimumWidth(100)
        self.btn_disarm.setEnabled(False)
        self.btn_disarm.clicked.connect(self.on_disarm)
        arm_layout.addWidget(self.btn_disarm)
        
        arm_layout.addStretch()
        layout.addWidget(arm_group)
        
        # === MOD SEÇİMİ ===
        # ArduSub SUB_MODE enum'a tam uyumlu
        # https://mavlink.io/en/messages/ardupilotmega.html#SUB_MODE
        mode_group = QGroupBox("ArduSub Uçuş Modu (SUB_MODE)")
        mode_layout = QHBoxLayout(mode_group)
        
        # Sadece ArduSub'da geçerli modlar
        # NOT: DEPTH_HOLD diye ayrı bir mod YOK.
        #      ArduSub'da depth hold = ALT_HOLD (SUB_MODE=2)
        mode_defs = [
            ("MANUAL",    "Manual\n(ID:19)"),
            ("STABILIZE", "Stabilize\n(ID:0)"),
            ("ALT_HOLD",  "Depth Hold\n(ID:2)"),
            ("POSHOLD",   "Pos Hold\n(ID:16)"),
            ("SURFACE",   "Surface\n(ID:9)"),
        ]
        
        self.mode_buttons = {}
        for mode_name, label in mode_defs:
            btn = QPushButton(label)
            btn.setMinimumWidth(90)
            btn.setMinimumHeight(45)
            btn.setProperty("mode_name", mode_name)
            btn.clicked.connect(
                lambda checked, m=mode_name: self.on_mode_change(m)
            )
            self.mode_buttons[mode_name] = btn
            mode_layout.addWidget(btn)
        
        self.mode_label = QLabel("Mevcut: ?")
        self.mode_label.setStyleSheet("color: #00d4ff; font-weight: bold; font-size: 13px;")
        mode_layout.addWidget(self.mode_label)
        
        mode_layout.addStretch()
        layout.addWidget(mode_group)
        
        # === DERİNLİK BİLGİSİ & HEDEF ===
        depth_outer = QHBoxLayout()
        
        # -- Derinlik Bilgisi --
        depth_info_group = QGroupBox("Derinlik Bilgisi (GLOBAL_POSITION_INT)")
        depth_info_layout = QGridLayout(depth_info_group)
        
        depth_info_layout.addWidget(QLabel("Derinlik:"), 0, 0)
        self.depth_label = QLabel("0.00 m")
        self.depth_label.setStyleSheet(
            "color: #00d4ff; font-size: 22px; font-weight: bold;"
        )
        depth_info_layout.addWidget(self.depth_label, 0, 1)
        
        depth_info_layout.addWidget(QLabel("Basınç:"), 1, 0)
        self.pressure_label = QLabel("1.013 bar")
        self.pressure_label.setStyleSheet(
            "color: #FFC107; font-size: 18px; font-weight: bold;"
        )
        depth_info_layout.addWidget(self.pressure_label, 1, 1)
        
        depth_info_layout.addWidget(QLabel("Basınç:"), 2, 0)
        self.pressure_atm_label = QLabel("1.00 atm")
        self.pressure_atm_label.setStyleSheet(
            "color: #FFC107; font-size: 14px;"
        )
        depth_info_layout.addWidget(self.pressure_atm_label, 2, 1)
        
        depth_outer.addWidget(depth_info_group)
        
        # -- Derinlik Hedefi --
        depth_target_group = QGroupBox("Derinlik Hedefi (SET_POSITION_TARGET_GLOBAL_INT)")
        dt_layout = QGridLayout(depth_target_group)
        
        dt_layout.addWidget(QLabel("Hedef (m):"), 0, 0)
        self.depth_target_input = QLineEdit("1.5")
        self.depth_target_input.setMaximumWidth(80)
        self.depth_target_input.setToolTip("Su seviyesinden metre cinsinden derinlik (pozitif)")
        dt_layout.addWidget(self.depth_target_input, 0, 1)
        
        dt_layout.addWidget(QLabel("Tolerans (m):"), 0, 2)
        self.depth_tolerance_input = QLineEdit("0.3")
        self.depth_tolerance_input.setMaximumWidth(60)
        dt_layout.addWidget(self.depth_tolerance_input, 0, 3)
        
        self.btn_go_depth = QPushButton("Hedefe In")
        self.btn_go_depth.setStyleSheet(
            "background: #1565C0; font-size: 13px; padding: 8px 20px;"
        )
        self.btn_go_depth.setEnabled(False)
        self.btn_go_depth.clicked.connect(self.on_go_depth)
        dt_layout.addWidget(self.btn_go_depth, 1, 0, 1, 2)
        
        self.btn_cancel_depth = QPushButton("Iptal")
        self.btn_cancel_depth.setStyleSheet(
            "background: #c62828; font-size: 13px; padding: 8px 20px;"
        )
        self.btn_cancel_depth.setEnabled(False)
        self.btn_cancel_depth.clicked.connect(self.on_cancel_depth)
        dt_layout.addWidget(self.btn_cancel_depth, 1, 2, 1, 2)
        
        self.depth_status_label = QLabel("Hedef yok")
        self.depth_status_label.setStyleSheet("color: #aaa; font-size: 12px;")
        dt_layout.addWidget(self.depth_status_label, 2, 0, 1, 4)
        
        depth_outer.addWidget(depth_target_group)
        layout.addLayout(depth_outer)
        
        # === PWM AYARLARI ===
        pwm_group = QGroupBox("PWM Ayarları")
        pwm_layout = QHBoxLayout(pwm_group)
        
        pwm_layout.addWidget(QLabel("PWM:"))
        self.pwm_input = QLineEdit("1700")
        self.pwm_input.setMaximumWidth(80)
        pwm_layout.addWidget(self.pwm_input)
        
        pwm_layout.addWidget(QLabel("Neutral:"))
        self.neutral_input = QLineEdit("1500")
        self.neutral_input.setMaximumWidth(80)
        pwm_layout.addWidget(self.neutral_input)
        
        pwm_layout.addStretch()
        layout.addWidget(pwm_group)
        
        # === HAREKET KONTROL ===
        control_group = QGroupBox("Hareket Kontrolü (Basılı Tut)")
        control_layout = QHBoxLayout(control_group)
        
        # Throttle
        throttle_frame = QFrame()
        throttle_layout = QVBoxLayout(throttle_frame)
        throttle_layout.addWidget(QLabel("THROTTLE"))
        
        btn_up = ControlButton("▲ YUKARI\n(R)", 'throttle', 'positive', self.controller)
        btn_up.setStyleSheet("background: #2196F3;")
        throttle_layout.addWidget(btn_up)
        self.control_buttons.append(btn_up)
        
        btn_down = ControlButton("▼ AŞAĞI\n(F)", 'throttle', 'negative', self.controller)
        btn_down.setStyleSheet("background: #2196F3;")
        throttle_layout.addWidget(btn_down)
        self.control_buttons.append(btn_down)
        
        control_layout.addWidget(throttle_frame)
        
        # Forward/Yaw
        forward_frame = QFrame()
        forward_layout = QVBoxLayout(forward_frame)
        forward_layout.addWidget(QLabel("FORWARD"))
        
        btn_forward = ControlButton("▲ İLERİ\n(W)", 'forward', 'positive', self.controller)
        btn_forward.setStyleSheet("background: #4CAF50;")
        forward_layout.addWidget(btn_forward)
        self.control_buttons.append(btn_forward)
        
        yaw_layout = QHBoxLayout()
        btn_yaw_l = ControlButton("↺ YAW L\n(Q)", 'yaw', 'negative', self.controller)
        btn_yaw_l.setStyleSheet("background: #9C27B0;")
        yaw_layout.addWidget(btn_yaw_l)
        self.control_buttons.append(btn_yaw_l)
        
        btn_yaw_r = ControlButton("YAW R ↻\n(E)", 'yaw', 'positive', self.controller)
        btn_yaw_r.setStyleSheet("background: #9C27B0;")
        yaw_layout.addWidget(btn_yaw_r)
        self.control_buttons.append(btn_yaw_r)
        forward_layout.addLayout(yaw_layout)
        
        btn_backward = ControlButton("▼ GERİ\n(S)", 'forward', 'negative', self.controller)
        btn_backward.setStyleSheet("background: #4CAF50;")
        forward_layout.addWidget(btn_backward)
        self.control_buttons.append(btn_backward)
        
        control_layout.addWidget(forward_frame)
        
        # Lateral
        lateral_frame = QFrame()
        lateral_layout = QVBoxLayout(lateral_frame)
        lateral_layout.addWidget(QLabel("LATERAL"))
        
        lat_btn_layout = QHBoxLayout()
        btn_left = ControlButton("◄ SOL\n(A)", 'lateral', 'negative', self.controller)
        btn_left.setStyleSheet("background: #FF9800;")
        lat_btn_layout.addWidget(btn_left)
        self.control_buttons.append(btn_left)
        
        btn_right = ControlButton("SAĞ ►\n(D)", 'lateral', 'positive', self.controller)
        btn_right.setStyleSheet("background: #FF9800;")
        lat_btn_layout.addWidget(btn_right)
        self.control_buttons.append(btn_right)
        lateral_layout.addLayout(lat_btn_layout)
        
        # Pitch
        lateral_layout.addWidget(QLabel("PITCH"))
        pitch_layout = QHBoxLayout()
        btn_pitch_up = ControlButton("PITCH+", 'pitch', 'positive', self.controller)
        btn_pitch_up.setStyleSheet("background: #00BCD4;")
        pitch_layout.addWidget(btn_pitch_up)
        self.control_buttons.append(btn_pitch_up)
        
        btn_pitch_down = ControlButton("PITCH-", 'pitch', 'negative', self.controller)
        btn_pitch_down.setStyleSheet("background: #00BCD4;")
        pitch_layout.addWidget(btn_pitch_down)
        self.control_buttons.append(btn_pitch_down)
        lateral_layout.addLayout(pitch_layout)
        
        # Roll
        lateral_layout.addWidget(QLabel("ROLL"))
        roll_layout = QHBoxLayout()
        btn_roll_l = ControlButton("ROLL L", 'roll', 'negative', self.controller)
        btn_roll_l.setStyleSheet("background: #E91E63;")
        roll_layout.addWidget(btn_roll_l)
        self.control_buttons.append(btn_roll_l)
        
        btn_roll_r = ControlButton("ROLL R", 'roll', 'positive', self.controller)
        btn_roll_r.setStyleSheet("background: #E91E63;")
        roll_layout.addWidget(btn_roll_r)
        self.control_buttons.append(btn_roll_r)
        lateral_layout.addLayout(roll_layout)
        
        control_layout.addWidget(lateral_frame)
        layout.addWidget(control_group)
        
        # === STOP BUTONU ===
        self.btn_stop = QPushButton("TÜM MOTORLARI DURDUR (SPACE)")
        self.btn_stop.setStyleSheet("""
            background: #b71c1c; 
            font-size: 18px; 
            padding: 15px;
            border-radius: 10px;
        """)
        self.btn_stop.clicked.connect(self.on_stop)
        layout.addWidget(self.btn_stop)
        
        # === KANAL DEĞERLERİ ===
        channel_group = QGroupBox("RC Kanal Değerleri")
        channel_layout = QHBoxLayout(channel_group)
        
        self.channel_labels = []
        names = ['Pitch', 'Roll', 'Throttle', 'Yaw', 'Forward', 'Lateral', 'CamPan', 'CamTilt']
        for i, name in enumerate(names):
            frame = QFrame()
            frame.setStyleSheet("background: #3a3a3a; border-radius: 5px; padding: 5px;")
            v = QVBoxLayout(frame)
            v.addWidget(QLabel(f"CH{i+1}"))
            v.addWidget(QLabel(name))
            lbl = QLabel("1500")
            lbl.setStyleSheet("color: #00d4ff; font-size: 16px; font-weight: bold;")
            v.addWidget(lbl)
            self.channel_labels.append(lbl)
            channel_layout.addWidget(frame)
        
        layout.addWidget(channel_group)
        
        # === LOG PANELI ===
        log_group = QGroupBox("MAVLink Log")
        log_layout = QVBoxLayout(log_group)
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(100)
        log_layout.addWidget(self.log_text)
        layout.addWidget(log_group)
        
        # Timer for UI updates (kanal değerleri)
        self.update_timer = QTimer()
        self.update_timer.timeout.connect(self.update_ui)
        self.update_timer.start(100)
        
    def setup_keyboard(self):
        """Klavye kısayolları"""
        self.key_map = {
            Qt.Key_W: ('forward', 'positive'),
            Qt.Key_S: ('forward', 'negative'),
            Qt.Key_A: ('lateral', 'negative'),
            Qt.Key_D: ('lateral', 'positive'),
            Qt.Key_Q: ('yaw', 'negative'),
            Qt.Key_E: ('yaw', 'positive'),
            Qt.Key_R: ('throttle', 'positive'),
            Qt.Key_F: ('throttle', 'negative'),
        }
        
    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
            
        if event.key() == Qt.Key_Space:
            self.on_stop()
            return
            
        if event.key() in self.key_map and event.key() not in self.active_keys:
            self.active_keys.add(event.key())
            channel, direction = self.key_map[event.key()]
            pwm = int(self.pwm_input.text() or 1700)
            neutral = int(self.neutral_input.text() or 1500)
            
            if direction == 'positive':
                value = pwm
            else:
                value = neutral - (pwm - neutral)
            
            self.controller.set_channel(channel, value)
            
    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
            
        if event.key() in self.key_map:
            self.active_keys.discard(event.key())
            channel, _ = self.key_map[event.key()]
            neutral = int(self.neutral_input.text() or 1500)
            self.controller.set_channel(channel, neutral)
    
    def update_ui(self):
        """UI güncelle - kanal değerleri ve buton PWM"""
        try:
            pwm = int(self.pwm_input.text() or 1700)
            neutral = int(self.neutral_input.text() or 1500)
            for btn in self.control_buttons:
                btn.set_pwm_values(pwm, neutral)
        except:
            pass
        
        for i, lbl in enumerate(self.channel_labels):
            val = self.controller.pwm_values[i]
            lbl.setText(str(val))
            if val != 1500:
                lbl.setStyleSheet("color: #4CAF50; font-size: 16px; font-weight: bold;")
            else:
                lbl.setStyleSheet("color: #00d4ff; font-size: 16px; font-weight: bold;")
    
    # ─── Signal Handlers (thread-safe) ──────────────────────
    
    def _on_status_update(self, connected, armed, mode):
        """Autopilot HEARTBEAT'ten gelen gerçek durum"""
        # Arm label
        if armed:
            self.arm_label.setText("● ARMED")
            self.arm_label.setStyleSheet(
                "color: red; font-size: 16px; font-weight: bold;"
            )
        else:
            self.arm_label.setText("● DISARMED")
            self.arm_label.setStyleSheet(
                "color: orange; font-size: 16px; font-weight: bold;"
            )
        
        # Mod label ve butonlar
        self.mode_label.setText(f"Mevcut: {mode}")
        for m, btn in self.mode_buttons.items():
            if m == mode:
                btn.setStyleSheet("background: #00d4ff; color: #1a1a2e;")
            else:
                btn.setStyleSheet("")
    
    def _on_mode_result(self, success, message):
        """Mod değiştirme sonucu"""
        if success:
            self._on_log(f"[OK] Mod: {message}")
        else:
            self._on_log(f"[HATA] Mod: {message}")
            QMessageBox.warning(
                self, "Mod Değiştirme",
                f"Mod değiştirilemedi:\n{message}"
            )
    
    def _on_arm_result(self, success, message):
        """Arm/Disarm sonucu"""
        if success:
            self._on_log(f"[OK] {message}")
        else:
            self._on_log(f"[HATA] {message}")
            QMessageBox.warning(
                self, "Arm/Disarm",
                f"İşlem başarısız:\n{message}"
            )
    
    def _on_log(self, message):
        """Log paneline mesaj ekle"""
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {message}")
        # Otomatik scroll
        scrollbar = self.log_text.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())
    
    def _on_depth_update(self, depth_m, pressure_bar):
        """GLOBAL_POSITION_INT'ten gelen derinlik verisi"""
        self.depth_label.setText(f"{depth_m:.2f} m")
        self.pressure_label.setText(f"{pressure_bar:.3f} bar")
        pressure_atm = pressure_bar / 1.01325
        self.pressure_atm_label.setText(f"{pressure_atm:.2f} atm")
        
        if depth_m > 0.1:
            self.depth_label.setStyleSheet(
                "color: #FF5722; font-size: 22px; font-weight: bold;"
            )
        else:
            self.depth_label.setStyleSheet(
                "color: #00d4ff; font-size: 22px; font-weight: bold;"
            )
        
        if self.controller._depth_target_active and self.controller._depth_target is not None:
            target_m = abs(self.controller._depth_target)
            error = abs(depth_m - target_m)
            self.depth_status_label.setText(
                f"Hedefe iniyor... Hedef: {target_m:.1f}m | "
                f"Mevcut: {depth_m:.2f}m | Fark: {error:.2f}m"
            )
            self.depth_status_label.setStyleSheet(
                "color: #FFC107; font-size: 12px; font-weight: bold;"
            )
    
    def _on_depth_reached(self, actual_depth):
        """Derinlik hedefine ulaşıldı"""
        self.depth_status_label.setText(
            f"Hedefe ulaşıldı: {actual_depth:.2f}m - ALT_HOLD aktif"
        )
        self.depth_status_label.setStyleSheet(
            "color: #4CAF50; font-size: 12px; font-weight: bold;"
        )
        self.btn_go_depth.setEnabled(True)
        self.btn_cancel_depth.setEnabled(False)
    
    # ─── Button Handlers ────────────────────────────────────
    
    def on_go_depth(self):
        """Derinlik hedefine in"""
        try:
            depth_m = float(self.depth_target_input.text())
            tolerance = float(self.depth_tolerance_input.text() or 0.3)
        except ValueError:
            QMessageBox.warning(self, "Hata", "Geçersiz derinlik değeri")
            return
        
        if depth_m <= 0:
            QMessageBox.warning(self, "Hata", "Derinlik pozitif olmalı (ör. 1.5)")
            return
        
        ok = self.controller.set_target_depth(depth_m, tolerance)
        if ok:
            self.btn_go_depth.setEnabled(False)
            self.btn_cancel_depth.setEnabled(True)
            self.depth_status_label.setText(
                f"ALT_HOLD'a geçiliyor, hedef: {depth_m:.1f}m..."
            )
            self.depth_status_label.setStyleSheet(
                "color: #FFC107; font-size: 12px; font-weight: bold;"
            )
    
    def on_cancel_depth(self):
        """Derinlik hedefini iptal et"""
        self.controller.cancel_depth_target()
        self.btn_go_depth.setEnabled(True)
        self.btn_cancel_depth.setEnabled(False)
        self.depth_status_label.setText("Hedef iptal edildi")
        self.depth_status_label.setStyleSheet("color: #aaa; font-size: 12px;")
    
    def on_connect(self):
        conn_str = self.conn_input.text().strip()
        if not conn_str:
            conn_str = DEFAULT_CONNECTION
            self.conn_input.setText(conn_str)
        
        success, msg = self.controller.connect(conn_str)
        if success:
            self.conn_label.setText(f"● {msg}")
            self.conn_label.setStyleSheet(
                "color: lime; font-size: 14px; font-weight: bold;"
            )
            self.btn_connect.setEnabled(False)
            self.btn_disconnect.setEnabled(True)
            self.conn_input.setEnabled(False)
            self.btn_arm.setEnabled(True)
            self.btn_disarm.setEnabled(True)
            self.btn_go_depth.setEnabled(True)
            self._on_log(f"Bağlantı kuruldu: {msg}")
        else:
            QMessageBox.critical(
                self, "Bağlantı Hatası",
                f"Bağlanamadı:\n{msg}\n\n"
                "SITL çalışıyor mu?\n"
                "  sim_vehicle.py ... --out=udp:127.0.0.1:14552\n\n"
                "Veya MAVProxy çalışıyor mu?\n"
                "  mavproxy.py ... --out udp:127.0.0.1:14552"
            )
    
    def on_disconnect(self):
        self.controller.disconnect()
        self.conn_label.setText("● Bağlı Değil")
        self.conn_label.setStyleSheet(
            "color: red; font-size: 14px; font-weight: bold;"
        )
        self.btn_connect.setEnabled(True)
        self.btn_disconnect.setEnabled(False)
        self.conn_input.setEnabled(True)
        self.btn_arm.setEnabled(False)
        self.btn_disarm.setEnabled(False)
        self.btn_go_depth.setEnabled(False)
        self.btn_cancel_depth.setEnabled(False)
        self.depth_status_label.setText("Hedef yok")
        self.depth_status_label.setStyleSheet("color: #aaa; font-size: 12px;")
        self._on_log("Bağlantı kesildi")
        
    def on_arm(self):
        """ARM komutu gönder - sonuç sinyallerle gelecek"""
        self.controller.arm()
    
    def on_disarm(self):
        """DISARM komutu gönder - sonuç sinyallerle gelecek"""
        self.controller.disarm()
    
    def on_mode_change(self, mode):
        """
        Mod değiştir - ArduSub dokümantasyonuna uygun
        Komut gönderilir, sonuç HEARTBEAT ile doğrulanır
        """
        self.controller.set_mode(mode)
    
    def on_stop(self):
        self.controller.stop_all()
        self.active_keys.clear()
    
    def closeEvent(self, event):
        self.controller.disconnect()
        event.accept()


def main():
    print("=" * 60)
    print("ROV CONTROL GUI - ArduSub SITL / Pixhawk - PyQt5")
    print("=" * 60)
    print()
    print("ArduSub Modları (SUB_MODE enum):")
    print("  MANUAL    = 19")
    print("  STABILIZE =  0")
    print("  ALT_HOLD  =  2  (Depth Hold)")
    print("  POSHOLD   = 16")
    print("  SURFACE   =  9")
    print()
    print("SITL Kullanımı:")
    print("  1) Gazebo: cd ~/bluerov2_gz && source ./setup.bash")
    print("     gz sim -v 3 -r worlds/bluerov2_heavy_underwater.world")
    print("  2) SITL:   cd ~/ardupilot")
    print("     sim_vehicle.py -v ArduSub -f vectored_6dof --model=JSON \\")
    print("       -L RATBeach -w --out=udp:127.0.0.1:14552 --console")
    print()
    print(f"Varsayılan bağlantı: {DEFAULT_CONNECTION}")
    print("  (GUI üzerinden değiştirilebilir)")
    print("=" * 60)
    print()
    print("Klavye Kısayolları:")
    print("  W/S   - İleri/Geri     (CH5)")
    print("  A/D   - Sol/Sağ        (CH6)")
    print("  Q/E   - Yaw Sol/Sağ    (CH4)")
    print("  R/F   - Yukarı/Aşağı   (CH3)")
    print("  SPACE - Tüm kanalları durdur")
    print("=" * 60)
    
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    
    # Dark theme
    palette = QPalette()
    palette.setColor(QPalette.Window, QColor(43, 43, 43))
    palette.setColor(QPalette.WindowText, Qt.white)
    palette.setColor(QPalette.Base, QColor(58, 58, 58))
    palette.setColor(QPalette.AlternateBase, QColor(43, 43, 43))
    palette.setColor(QPalette.ToolTipBase, Qt.white)
    palette.setColor(QPalette.ToolTipText, Qt.white)
    palette.setColor(QPalette.Text, Qt.white)
    palette.setColor(QPalette.Button, QColor(58, 58, 58))
    palette.setColor(QPalette.ButtonText, Qt.white)
    palette.setColor(QPalette.BrightText, Qt.red)
    palette.setColor(QPalette.Highlight, QColor(0, 212, 255))
    palette.setColor(QPalette.HighlightedText, Qt.black)
    app.setPalette(palette)
    
    window = MainWindow()
    window.show()
    
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
