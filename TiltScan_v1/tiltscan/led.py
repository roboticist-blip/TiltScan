"""Status LED on a GPIO pin (LED + 330 ohm to GND). Uses gpiozero (works on Pi 5).

States (one LED, distinguishable by pattern):
  BOOT      3 quick flashes
  READY     slow blink  (1 Hz)      sensors OK, not recording
  RECORDING solid on
  WEAK      fast blink  (5 Hz)      recording but data quality poor (too fast, too close, few points)
  ERROR     double-pulse repeating  lidar/camera lost
Falls back to console printing when no GPIO is available (e.g. on a laptop).
"""
import threading
import time

PATTERNS = {
    "BOOT": [(0.1, 1), (0.1, 0)] * 3 + [(0.5, 0)],
    "READY": [(0.5, 1), (0.5, 0)],
    "RECORDING": [(0.5, 1)],
    "WEAK": [(0.1, 1), (0.1, 0)],
    "ERROR": [(0.1, 1), (0.1, 0), (0.1, 1), (0.7, 0)],
}


class StatusLED:
    def __init__(self, gpio=17):
        try:
            from gpiozero import LED
            self.led = LED(gpio)
        except Exception as e:           # no GPIO available
            print(f"[led] GPIO unavailable ({e}); printing states instead")
            self.led = None
        self.state = "BOOT"
        self._stop = False
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def set(self, state):
        if state != self.state:
            if self.led is None:
                print(f"[led] {state}")
            self.state = state

    def _run(self):
        last = None
        while not self._stop:
            cur = self.state
            for dur, level in PATTERNS[cur]:
                if cur != self.state:
                    break
                if self.led:
                    self.led.on() if level else self.led.off()
                time.sleep(dur)
            if cur == "BOOT" and self.state == "BOOT":
                self.state = "READY"

    def close(self):
        self._stop = True
        if self.led:
            self.led.off()
            self.led.close()
