"""How hard the board is working, as a stand-in for power use: the UNO Q has no documented current sensor.

Everything comes from small files the Linux kernel keeps, so reading it costs next to nothing. If the kernel
does offer voltage, current or power readings, they are found and included.
"""
import glob
import os
import time

SENSORS = ("/sys/class/power_supply/*/voltage_now", "/sys/class/power_supply/*/current_now", "/sys/class/power_supply/*/power_now",
           "/sys/class/hwmon/hwmon*/in*_input", "/sys/class/hwmon/hwmon*/curr*_input", "/sys/class/hwmon/hwmon*/power*_input")


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def _number(path):
    try:
        return float(_read(path))
    except (TypeError, ValueError):
        return None


class Health:
    def __init__(self):
        self.started = time.monotonic()
        self.temps = glob.glob("/sys/class/thermal/thermal_zone*/temp")
        self.freqs = glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq")
        self.sensors = [p for s in SENSORS for p in sorted(glob.glob(s)) if _number(p) is not None]
        self.last = self._cpu()

    def uptime(self):
        """Seconds since the whole board started, or None."""
        text = _read("/proc/uptime")
        return float(text.split()[0]) if text else None

    @staticmethod
    def _cpu():
        text = _read("/proc/stat")
        t = [int(v) for v in text.splitlines()[0].split()[1:9]] if text else [0] * 8
        return sum(t), t[3] + t[4], time.process_time(), time.monotonic()      # all, idle, this app, clock

    def _supply(self, path):
        """Name and value in V, A or W. power_supply counts in millionths; hwmon in thousandths, but power in millionths."""
        kind = os.path.basename(path)
        folder = os.path.dirname(path)
        name = _read(folder + "/name") or os.path.basename(folder)
        small = "power_supply" in path or kind.startswith("power")
        unit = "W" if kind.startswith("power") else "A" if kind.startswith("curr") else "V"
        return f"{name} {kind.split('_')[0]}", round(_number(path) / (1e6 if small else 1e3), 3), unit

    def read(self):
        now, was = self._cpu(), self.last
        self.last = now
        total, wall = now[0] - was[0], now[3] - was[3]
        temps = [t / 1000 for t in map(_number, self.temps) if t is not None and 0 < t < 150000]
        freqs = [f / 1e6 for f in map(_number, self.freqs) if f]
        supply = []
        for path in self.sensors:
            if _number(path) is not None:
                supply.append(self._supply(path))
        return {"up": self.uptime(), "app": round(now[3] - self.started, 1),
                "cpu": round(100 * (1 - (now[1] - was[1]) / total)) if total else None,     # % of all four cores
                "appCpu": round(100 * (now[2] - was[2]) / wall) if wall else None,          # % of one core
                "temp": round(max(temps), 1) if temps else None, "ghz": round(max(freqs), 2) if freqs else None,
                "supply": supply}


def describe(h):
    parts = [f"up {h['up']:.0f} s" if h["up"] is not None else None,
             f"processor {h['cpu']}%" if h["cpu"] is not None else None,
             f"this app {h['appCpu']}% of one core" if h["appCpu"] is not None else None,
             f"{h['temp']} °C" if h["temp"] is not None else None,
             f"{h['ghz']} GHz" if h["ghz"] is not None else None,
             *(f"{name} {value} {unit}" for name, value, unit in h["supply"])]
    return ", ".join(p for p in parts if p)
