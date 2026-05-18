import time
import gpiozero

LASER_GPIO_PIN = 18

class LaserControl:
    def __init__(self):
        self._fire_end_time = 0.0
        self._is_firing = False
        try:
            self.laser = gpiozero.DigitalOutputDevice(LASER_GPIO_PIN, active_high=True, initial_value=False)
            print(f"Laser initialized on BCM GPIO {LASER_GPIO_PIN}")
        except Exception as e:
            print(f"Failed to initialize laser on GPIO {LASER_GPIO_PIN}: {e}")
            self.laser = None

    def fire(self, duration_s=0.15):
        if self.laser and not self._is_firing:
            self.laser.on()
            self._fire_end_time = time.time() + duration_s
            self._is_firing = True
            print(f"Laser fire started (will run for {duration_s}s)")
        elif not self.laser:
            print(f"Laser fire command ignored (MOSFET dummy run for {duration_s}s)")

    def tick(self):
        """Call this every main-loop iteration."""
        if self._is_firing and time.time() >= self._fire_end_time:
            if self.laser:
                self.laser.off()
            self._is_firing = False
            print("Laser fire stopped")

    def cleanup(self):
        if self.laser:
            self.laser.off()
            self.laser.close()
        self._is_firing = False
