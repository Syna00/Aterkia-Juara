"""
thruster/driver.py  -  Driver thruster ROV (versi kasar / draft)

Tugas: Anggota 4 (Seto) - Thruster (Hardware & Driver)

Arsitektur:
    movement.py  ->  ThrusterDriver  ->  Backend  ->  (Arduino/ESP32)  ->  ESC  ->  thruster

Backend bisa diganti tanpa mengubah logika driver:
    - SimBackend    : simulasi, tanpa hardware (default)
    - SerialBackend : kirim perintah ke mikrokontroler lewat USB serial

SEMUA ANGKA DI BAWAH ADALAH PLACEHOLDER. Sesuaikan setelah komponen fix.
"""

from __future__ import annotations

import threading
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Dict, List, Optional

# ---------------------------------------------------------------------------
# KONFIGURASI (placeholder - ganti sesuai komponen asli)
# ---------------------------------------------------------------------------

PWM_MIN = 1100        # us, putaran mundur penuh (tergantung ESC)
PWM_NEUTRAL = 1500    # us, berhenti
PWM_MAX = 1900        # us, putaran maju penuh (tergantung ESC)

DEADBAND = 0.05       # |nilai| di bawah ini dianggap 0 (hindari getar di netral)
MAX_THRUST = 0.60     # batas aman daya (0.0 - 1.0); naikkan setelah uji
RAMP_STEP = 0.15      # perubahan maksimum per pemanggilan set_thrust (anti-hentakan)

ARM_DELAY_S = 2.0     # lama sinyal netral saat arming ESC (di Sim dilewati)

SERIAL_PORT = "COM3"  # Windows: "COM3", Linux: "/dev/ttyUSB0" atau "/dev/ttyACM0"
SERIAL_BAUD = 115200


@dataclass(frozen=True)
class ThrusterConfig:
    name: str          # nama bebas, dipakai movement.py
    channel: int       # nomor kanal/pin di mikrokontroler
    invert: bool = False  # True jika arah putar terbalik saat dipasang


# Contoh 6 thruster: 4 horizontal (vectored) + 2 vertikal
THRUSTERS: List[ThrusterConfig] = [
    ThrusterConfig("front_left",  channel=0),
    ThrusterConfig("front_right", channel=1, invert=True),
    ThrusterConfig("rear_left",   channel=2),
    ThrusterConfig("rear_right",  channel=3, invert=True),
    ThrusterConfig("vert_left",   channel=4),
    ThrusterConfig("vert_right",  channel=5, invert=True),
]


# ---------------------------------------------------------------------------
# BACKEND
# ---------------------------------------------------------------------------

class Backend(ABC):
    """Lapisan komunikasi ke hardware. Ganti implementasi tanpa ubah driver."""

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def send_pwm(self, channel: int, microseconds: int) -> None: ...

    @abstractmethod
    def close(self) -> None: ...


class SimBackend(Backend):
    """Backend simulasi: menyimpan nilai terakhir, tidak butuh hardware."""

    def __init__(self, verbose: bool = True):
        self.verbose = verbose
        self.last_pwm: Dict[int, int] = {}
        self.is_open = False

    def open(self) -> None:
        self.is_open = True
        if self.verbose:
            print("[SIM] backend dibuka")

    def send_pwm(self, channel: int, microseconds: int) -> None:
        if not self.is_open:
            raise RuntimeError("SimBackend belum dibuka")
        self.last_pwm[channel] = microseconds
        if self.verbose:
            print(f"[SIM] ch{channel} -> {microseconds} us")

    def close(self) -> None:
        self.is_open = False
        if self.verbose:
            print("[SIM] backend ditutup")


class SerialBackend(Backend):
    """
    Kirim perintah ke Arduino/ESP32 lewat USB serial.

    Protokol (placeholder, sketch mikrokontroler harus mengikuti ini):
        "T<channel>:<microseconds>\\n"   contoh: "T0:1600\\n"
    """

    def __init__(self, port: str = SERIAL_PORT, baud: int = SERIAL_BAUD):
        self.port = port
        self.baud = baud
        self._ser = None

    def open(self) -> None:
        import serial  # pip install pyserial (diimpor di sini agar Sim tidak butuh)

        self._ser = serial.Serial(self.port, self.baud, timeout=1)
        time.sleep(2.0)  # Arduino biasanya reset saat port dibuka

    def send_pwm(self, channel: int, microseconds: int) -> None:
        if self._ser is None:
            raise RuntimeError("SerialBackend belum dibuka")
        self._ser.write(f"T{channel}:{microseconds}\n".encode("ascii"))

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None


# ---------------------------------------------------------------------------
# DRIVER
# ---------------------------------------------------------------------------

def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def thrust_to_pwm(value: float) -> int:
    """Petakan -1.0..1.0 ke PWM_MIN..PWM_MAX (0 -> PWM_NEUTRAL)."""
    value = _clamp(value, -1.0, 1.0)
    if value >= 0:
        return round(PWM_NEUTRAL + value * (PWM_MAX - PWM_NEUTRAL))
    return round(PWM_NEUTRAL + value * (PWM_NEUTRAL - PWM_MIN))


class ThrusterDriver:
    """
    Antarmuka utama untuk movement.py.

    Nilai thrust: float -1.0 (mundur penuh) .. 0.0 (stop) .. +1.0 (maju penuh)
    """

    def __init__(
        self,
        backend: Optional[Backend] = None,
        thrusters: Optional[List[ThrusterConfig]] = None,
    ):
        self.backend: Backend = backend or SimBackend()
        self.thrusters = {t.name: t for t in (thrusters or THRUSTERS)}
        self._current: Dict[str, float] = {name: 0.0 for name in self.thrusters}
        self._lock = threading.Lock()
        self._ready = False

    # --- siklus hidup -----------------------------------------------------

    def init_thrusters(self) -> None:
        """Buka koneksi dan arming ESC dengan sinyal netral."""
        self.backend.open()
        for t in self.thrusters.values():
            self.backend.send_pwm(t.channel, PWM_NEUTRAL)
        if not isinstance(self.backend, SimBackend):
            time.sleep(ARM_DELAY_S)
        self._ready = True

    def shutdown(self) -> None:
        """Hentikan semua thruster lalu tutup koneksi."""
        try:
            self.stop_all()
        finally:
            self.backend.close()
            self._ready = False

    def __enter__(self) -> "ThrusterDriver":
        self.init_thrusters()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.shutdown()  # selalu stop, walau program error

    # --- kontrol ----------------------------------------------------------

    def set_thrust(self, name: str, value: float, ramp: bool = True) -> float:
        """
        Atur satu thruster. Mengembalikan nilai yang benar-benar diterapkan
        (setelah deadband, batas aman, dan ramp).
        """
        if not self._ready:
            raise RuntimeError("Driver belum di-init. Panggil init_thrusters().")
        if name not in self.thrusters:
            raise KeyError(f"Thruster '{name}' tidak dikenal: {list(self.thrusters)}")

        with self._lock:
            target = _clamp(value, -1.0, 1.0)
            if abs(target) < DEADBAND:
                target = 0.0
            target = _clamp(target, -MAX_THRUST, MAX_THRUST)

            if ramp:
                prev = self._current[name]
                target = _clamp(target, prev - RAMP_STEP, prev + RAMP_STEP)

            cfg = self.thrusters[name]
            out = -target if cfg.invert else target
            self.backend.send_pwm(cfg.channel, thrust_to_pwm(out))
            self._current[name] = target
            return target

    def set_all(self, values: Dict[str, float], ramp: bool = True) -> Dict[str, float]:
        """Atur banyak thruster sekaligus. Thruster yang tidak disebut dibiarkan."""
        return {n: self.set_thrust(n, v, ramp) for n, v in values.items()}

    def stop_all(self) -> None:
        """Hentikan semua thruster segera (tanpa ramp). Aman dipanggil kapan saja."""
        with self._lock:
            for name, cfg in self.thrusters.items():
                self.backend.send_pwm(cfg.channel, PWM_NEUTRAL)
                self._current[name] = 0.0

    # --- status -----------------------------------------------------------

    def get_state(self) -> Dict[str, float]:
        """Nilai thrust terakhir tiap thruster (untuk panel status GUI)."""
        with self._lock:
            return dict(self._current)


# ---------------------------------------------------------------------------
# DEMO: python driver.py
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    # Ganti ke ThrusterDriver(SerialBackend("COM3")) saat hardware sudah siap
    with ThrusterDriver(SimBackend(verbose=True)) as drv:
        print("\n-- maju bertahap --")
        for _ in range(4):
            drv.set_all({n: 0.5 for n in drv.thrusters})

        print("\n-- stop --")
        drv.stop_all()

        print("\n-- state --")
        print(drv.get_state())