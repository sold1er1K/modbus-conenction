from typing import Dict, List
import time


class PumpPanelSimulator:
    """Симулятор панели управления для тестирования"""

    def __init__(self, controller: FirePumpController):
        self.controller = controller

    def display_rpm(self, rpm: int):
        """Отображение RPM на тахометре"""
        # Преобразование RPM в цифры для 5-позиционного дисплея
        rpm_str = f"{rpm:05d}"

        digits = []
        for i, char in enumerate(rpm_str):
            digits.append(int(char))

        success = self.controller.set_tacho_digits(
            pos1=digits[0], dot1=False,
            pos2=digits[1], dot2=False,
            pos3=digits[2], dot3=False,
            pos4=digits[3], dot4=False,
            pos5=digits[4]
        )
        return success

    def display_pressure(self, pressure: float):
        """Отображение давления на приборах"""
        # Нормализация давления к диапазону 0-100
        normalized = max(0, min(100, int(pressure * 5)))  # пример масштабирования

        success1 = self.controller.set_manometer(normalized)
        success2 = self.controller.set_manovacuum(normalized // 2)  # для примера

        return success1 and success2

    def set_operation_leds(self, running: bool = False, alarm: bool = False):
        """Установка светодиодов операционного режима"""
        leds = {
            'abc_power': True,  # Питание всегда включено
            'abc_vacuum': running,
            'abc_pump_filled': running,
            'abc_alarm': alarm
        }
        return self.controller.set_leds(leds)


class PumpDataLogger:
    """Логгер данных насоса"""

    def __init__(self, controller: FirePumpController, log_interval: float = 1.0):
        self.controller = controller
        self.log_interval = log_interval
        self._logging = False
        self._log_thread = None

    def start_logging(self, filename: str = "pump_data.log"):
        """Запуск логирования данных"""
        self._logging = True
        self._log_thread = threading.Thread(
            target=self._log_loop,
            args=(filename,),
            daemon=True
        )
        self._log_thread.start()

    def stop_logging(self):
        """Остановка логирования"""
        self._logging = False
        if self._log_thread:
            self._log_thread.join(timeout=2)

    def _log_loop(self, filename: str):
        """Цикл логирования"""
        with open(filename, 'w', encoding='utf-8') as f:
            f.write("timestamp,knob_3,knob_6,manovacuum,manometer,abc_start,abc_stop\n")

            while self._logging:
                try:
                    status = self.controller.get_full_status()

                    log_line = (
                        f"{status['timestamp']},"
                        f"{status['knobs'][3]},"
                        f"{status['knobs'][6]},"
                        f"{status['instruments']['manovacuum_8']},"
                        f"{status['instruments']['manometer_14']},"
                        f"{status['buttons']['abc_start']},"
                        f"{status['buttons']['abc_stop']}\n"
                    )

                    f.write(log_line)
                    f.flush()

                    time.sleep(self.log_interval)

                except Exception as e:
                    print(f"Ошибка логирования: {e}")
                    time.sleep(1)