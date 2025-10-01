import logging
import time
from typing import Dict, Optional, List, Tuple, Any
from enum import Enum, IntFlag
import threading
from dataclasses import dataclass

try:
    from pymodbus.client import ModbusTcpClient, ModbusSerialClient
    from pymodbus.exceptions import ModbusException
    from pymodbus.pdu import ExceptionResponse
except ImportError:
    print("Установите pymodbus: pip install pymodbus")


class ButtonState(IntFlag):
    """Состояния кнопок панели управления"""
    BUTTON_1 = 1 << 0
    BUTTON_2 = 1 << 1
    BUTTON_3 = 1 << 2
    BUTTON_4 = 1 << 3
    BUTTON_5 = 1 << 4
    BUTTON_6 = 1 << 5
    BUTTON_7 = 1 << 6
    BUTTON_8 = 1 << 7
    BUTTON_9 = 1 << 8
    TACHO_MODE = 1 << 9
    ABC_START = 1 << 10
    ABC_STOP = 1 << 11
    ABC_POWER_ON = 1 << 12
    ABC_MODE_AUTO = 1 << 13


class LEDState(IntFlag):
    """Состояния светодиодов панели управления"""
    LED_BUTTON_1 = 1 << 0
    LED_BUTTON_2 = 1 << 1
    LED_BUTTON_3 = 1 << 2
    LED_BUTTON_4 = 1 << 3
    LED_BUTTON_5 = 1 << 4
    LED_BUTTON_7 = 1 << 5
    LED_BUTTON_8 = 1 << 6
    LED_10 = 1 << 7
    LED_11 = 1 << 8
    TACHO_RPM = 1 << 9
    TACHO_HOURS = 1 << 10
    ABC_POWER = 1 << 11
    ABC_VACUUM = 1 << 12
    ABC_PUMP_FILLED = 1 << 13
    ABC_ALARM = 1 << 14


class FirePumpController:
    """
    Централизованный контроллер пожарного насоса через Modbus
    с поддержкой полной карты регистров
    """

    # Адреса регистров Modbus (Holding Registers)
    REG_FIRMWARE_VERSION = 0      # Версия прошивки
    REG_BUTTON_STATES = 1         # Состояния кнопок
    REG_KNOB_3 = 2                # Положение ручки 3 (0-100)
    REG_KNOB_6 = 3                # Положение ручки 6 (0-100)
    REG_KNOB_11 = 4               # Положение ручки 11 (0-100)
    REG_KNOB_12 = 5               # Положение ручки 12 (0-100)
    REG_KNOB_13 = 6               # Положение ручки 13 (0-100)
    REG_KNOB_15 = 7               # Положение ручки 15 (0-100)
    REG_KNOB_16 = 8               # Положение ручки 16 (0-100)
    REG_KNOB_17 = 9               # Положение ручки 17 (0-100)
    REG_KNOB_18 = 10              # Положение ручки 18 (0-100)
    REG_LED_STATES = 11           # Состояние светодиодов
    REG_LINEAR_INDICATORS = 12    # Линейные индикаторы 12 и 13
    REG_TACHO_DIGITS_1_2 = 13     # Цифры тахометра позиции 1-2
    REG_TACHO_DIGITS_3_4 = 14     # Цифры тахометра позиции 3-4
    REG_TACHO_DIGIT_5 = 15        # Цифра тахометра позиции 5
    REG_MANOVACUUM_8 = 16         # Мановакууметр 8 (0-100)
    REG_MANOMETER_14 = 17         # Манометр 14 (0-100)

    def __init__(self,
                 host: str = "localhost",
                 port: int = 502,
                 slave_id: int = 1,
                 connection_type: str = "tcp",
                 serial_port: str = "/dev/ttyUSB0",
                 baudrate: int = 9600):
        """
        Инициализация контроллера
        """
        self.host = host
        self.port = port
        self.slave_id = slave_id
        self.connection_type = connection_type
        self.serial_port = serial_port
        self.baudrate = baudrate

        self.client = None
        self._connected = False
        self._monitoring = False
        self._monitor_thread = None

        # Текущее состояние
        self.firmware_version = "0.0.0"
        self.button_states = ButtonState(0)
        self.knob_positions = {
            3: 0, 6: 0, 11: 0, 12: 0, 13: 0,
            15: 0, 16: 0, 17: 0, 18: 0
        }
        self.led_states = LEDState(0)
        self.linear_indicators = (0, 0)
        self.tacho_digits = {
            'pos1_2': (0, False, 0, False),
            'pos3_4': (0, False, 0, False),
            'pos5': 0
        }
        self.manovacuum_8 = 0
        self.manometer_14 = 0

        self._lock = threading.Lock()

        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger("FirePumpController")

    def connect(self) -> bool:
        """Установка соединения с устройством"""
        try:
            if self.connection_type == "tcp":
                self.client = ModbusTcpClient(
                    self.host,
                    port=self.port,
                    timeout=5
                )
            else:
                self.client = ModbusSerialClient(
                    port=self.serial_port,
                    baudrate=self.baudrate,
                    timeout=5
                )

            self._connected = self.client.connect()

            if self._connected:
                self.logger.info(f"Успешное подключение к {self.host}:{self.port}")
                self._read_firmware_version()
                self.start_monitoring()
            else:
                self.logger.error("Не удалось подключиться к устройству")

            return self._connected

        except Exception as e:
            self.logger.error(f"Ошибка подключения: {e}")
            return False

    def disconnect(self):
        """Отключение от устройства"""
        self.stop_monitoring()
        if self.client:
            self.client.close()
        self._connected = False
        self.logger.info("Отключено от устройства")

    def start_monitoring(self):
        """Запуск фонового мониторинга параметров"""
        if self._monitoring:
            return

        self._monitoring = True
        self._monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._monitor_thread.start()
        self.logger.info("Запущен мониторинг параметров")

    def stop_monitoring(self):
        """Остановка мониторинга"""
        self._monitoring = False
        if self._monitor_thread:
            self._monitor_thread.join(timeout=2)
        self.logger.info("Мониторинг параметров остановлен")

    def _monitor_loop(self):
        """Цикл мониторинга всех параметров"""
        while self._monitoring:
            try:
                if not self._connected:
                    time.sleep(1)
                    continue

                self._read_all_parameters()
                time.sleep(0.1)

            except Exception as e:
                self.logger.error(f"Ошибка в цикле мониторинга: {e}")
                time.sleep(1)

    def _read_all_parameters(self):
        """Чтение всех параметров одним запросом"""
        try:
            result = self.client.read_holding_registers(
                self.REG_BUTTON_STATES,
                count=17,
                slave=self.slave_id
            )

            if result.isError() or isinstance(result, ExceptionResponse):
                return

            registers = result.registers

            with self._lock:
                # Обработка состояний кнопок
                self.button_states = ButtonState(registers[0])

                # Положения ручек
                self.knob_positions[3] = registers[1]
                self.knob_positions[6] = registers[2]
                self.knob_positions[11] = registers[3]
                self.knob_positions[12] = registers[4]
                self.knob_positions[13] = registers[5]
                self.knob_positions[15] = registers[6]
                self.knob_positions[16] = registers[7]
                self.knob_positions[17] = registers[8]
                self.knob_positions[18] = registers[9]

                # Состояния светодиодов
                self.led_states = LEDState(registers[10])

                # Линейные индикаторы
                linear_value = registers[11]
                self.linear_indicators = (
                    (linear_value >> 8) & 0xFF,  # column12
                    linear_value & 0xFF          # column13
                )

                # Цифры тахометра
                self._parse_tacho_digits(registers[12], registers[13], registers[14])

                # Приборы
                self.manovacuum_8 = registers[15]
                self.manometer_14 = registers[16]

        except Exception as e:
            self.logger.error(f"Ошибка чтения параметров: {e}")

    def _read_firmware_version(self):
        """Чтение версии прошивки"""
        try:
            result = self.client.read_holding_registers(
                self.REG_FIRMWARE_VERSION,
                count=1,
                slave=self.slave_id
            )

            if not result.isError() and not isinstance(result, ExceptionResponse):
                version_word = result.registers[0]
                major = (version_word >> 8) & 0xFF
                minor = version_word & 0xFF
                self.firmware_version = f"{major}.{minor}.0"
                self.logger.info(f"Версия прошивки: {self.firmware_version}")

        except Exception as e:
            self.logger.error(f"Ошибка чтения версии прошивки: {e}")

    def _parse_tacho_digits(self, reg_1_2: int, reg_3_4: int, reg_5: int):
        """Парсинг цифр тахометра из регистров"""
        # Позиции 1-2
        self.tacho_digits['pos1_2'] = (
            (reg_1_2 >> 12) & 0xF,    # digit1
            bool((reg_1_2 >> 8) & 0xF), # dot1
            (reg_1_2 >> 4) & 0xF,     # digit2
            bool(reg_1_2 & 0xF)       # dot2
        )

        # Позиции 3-4
        self.tacho_digits['pos3_4'] = (
            (reg_3_4 >> 12) & 0xF,    # digit3
            bool((reg_3_4 >> 8) & 0xF), # dot3
            (reg_3_4 >> 4) & 0xF,     # digit4
            bool(reg_3_4 & 0xF)       # dot4
        )

        # Позиция 5
        self.tacho_digits['pos5'] = (reg_5 >> 12) & 0xF

    # === МЕТОДЫ ЧТЕНИЯ ===

    def get_firmware_version(self) -> str:
        """Получение версии прошивки"""
        return self.firmware_version

    def get_button_states(self) -> Dict[str, bool]:
        """Получение состояний всех кнопок"""
        with self._lock:
            return {
                'button_1': bool(self.button_states & ButtonState.BUTTON_1),
                'button_2': bool(self.button_states & ButtonState.BUTTON_2),
                'button_3': bool(self.button_states & ButtonState.BUTTON_3),
                'button_4': bool(self.button_states & ButtonState.BUTTON_4),
                'button_5': bool(self.button_states & ButtonState.BUTTON_5),
                'button_6': bool(self.button_states & ButtonState.BUTTON_6),
                'button_7': bool(self.button_states & ButtonState.BUTTON_7),
                'button_8': bool(self.button_states & ButtonState.BUTTON_8),
                'button_9': bool(self.button_states & ButtonState.BUTTON_9),
                'tacho_mode': bool(self.button_states & ButtonState.TACHO_MODE),
                'abc_start': bool(self.button_states & ButtonState.ABC_START),
                'abc_stop': bool(self.button_states & ButtonState.ABC_STOP),
                'abc_power_on': bool(self.button_states & ButtonState.ABC_POWER_ON),
                'abc_mode_auto': bool(self.button_states & ButtonState.ABC_MODE_AUTO),
            }

    def get_knob_positions(self) -> Dict[int, int]:
        """Получение положений всех ручек"""
        with self._lock:
            return self.knob_positions.copy()

    def get_led_states(self) -> Dict[str, bool]:
        """Получение состояний всех светодиодов"""
        with self._lock:
            return {
                'led_button_1': bool(self.led_states & LEDState.LED_BUTTON_1),
                'led_button_2': bool(self.led_states & LEDState.LED_BUTTON_2),
                'led_button_3': bool(self.led_states & LEDState.LED_BUTTON_3),
                'led_button_4': bool(self.led_states & LEDState.LED_BUTTON_4),
                'led_button_5': bool(self.led_states & LEDState.LED_BUTTON_5),
                'led_button_7': bool(self.led_states & LEDState.LED_BUTTON_7),
                'led_button_8': bool(self.led_states & LEDState.LED_BUTTON_8),
                'led_10': bool(self.led_states & LEDState.LED_10),
                'led_11': bool(self.led_states & LEDState.LED_11),
                'tacho_rpm': bool(self.led_states & LEDState.TACHO_RPM),
                'tacho_hours': bool(self.led_states & LEDState.TACHO_HOURS),
                'abc_power': bool(self.led_states & LEDState.ABC_POWER),
                'abc_vacuum': bool(self.led_states & LEDState.ABC_VACUUM),
                'abc_pump_filled': bool(self.led_states & LEDState.ABC_PUMP_FILLED),
                'abc_alarm': bool(self.led_states & LEDState.ABC_ALARM),
            }

    def get_linear_indicators(self) -> Tuple[int, int]:
        """Получение состояний линейных индикаторов"""
        with self._lock:
            return self.linear_indicators

    def get_tacho_display(self) -> Dict[str, Any]:
        """Получение состояния дисплея тахометра"""
        with self._lock:
            return self.tacho_digits.copy()

    def get_instruments(self) -> Dict[str, int]:
        """Получение показаний приборов"""
        with self._lock:
            return {
                'manovacuum_8': self.manovacuum_8,
                'manometer_14': self.manometer_14
            }

    def get_full_status(self) -> Dict[str, Any]:
        """Получение полного статуса системы"""
        return {
            'firmware_version': self.firmware_version,
            'buttons': self.get_button_states(),
            'knobs': self.get_knob_positions(),
            'leds': self.get_led_states(),
            'linear_indicators': self.get_linear_indicators(),
            'tacho_display': self.get_tacho_display(),
            'instruments': self.get_instruments(),
            'timestamp': time.time()
        }

    # === МЕТОДЫ ЗАПИСИ ===

    def set_leds(self, leds: Dict[str, bool]) -> bool:
        """
        Установка состояний светодиодов
        """
        try:
            current_leds = LEDState(self.led_states.value)

            # Обновление состояний
            for led_name, state in leds.items():
                led_enum = getattr(LEDState, led_name.upper(), None)
                if led_enum is not None:
                    if state:
                        current_leds |= led_enum
                    else:
                        current_leds &= ~led_enum

            # Запись в устройство
            result = self.client.write_register(
                self.REG_LED_STATES,
                current_leds.value,
                slave=self.slave_id
            )

            success = not result.isError()
            if success:
                with self._lock:
                    self.led_states = current_leds
                self.logger.info(f"Светодиоды обновлены: {leds}")
            else:
                self.logger.error("Ошибка установки светодиодов")

            return success

        except Exception as e:
            self.logger.error(f"Ошибка установки светодиодов: {e}")
            return False

    def set_linear_indicators(self, column12: int, column13: int) -> bool:
        """
        Установка линейных индикаторов
        """
        try:
            value = (column12 << 8) | column13

            result = self.client.write_register(
                self.REG_LINEAR_INDICATORS,
                value,
                slave=self.slave_id
            )

            success = not result.isError()
            if success:
                with self._lock:
                    self.linear_indicators = (column12, column13)
                self.logger.info(f"Линейные индикаторы установлены: 12={column12:08b}, 13={column13:08b}")
            else:
                self.logger.error("Ошибка установки линейных индикаторов")

            return success

        except Exception as e:
            self.logger.error(f"Ошибка установки линейных индикаторов: {e}")
            return False

    def set_tacho_digits(self,
                        pos1: int = None, dot1: bool = None,
                        pos2: int = None, dot2: bool = None,
                        pos3: int = None, dot3: bool = None,
                        pos4: int = None, dot4: bool = None,
                        pos5: int = None) -> bool:
        """
        Установка цифр на тахометре
        """
        try:
            if any(v is not None for v in [pos1, dot1, pos2, dot2]):
                current_1_2 = self._read_register(self.REG_TACHO_DIGITS_1_2) or 0
                new_1_2 = self._update_tacho_register(current_1_2, pos1, dot1, pos2, dot2)

                result = self.client.write_register(
                    self.REG_TACHO_DIGITS_1_2,
                    new_1_2,
                    slave=self.slave_id
                )
                if result.isError():
                    return False

            if any(v is not None for v in [pos3, dot3, pos4, dot4]):
                current_3_4 = self._read_register(self.REG_TACHO_DIGITS_3_4) or 0
                new_3_4 = self._update_tacho_register(current_3_4, pos3, dot3, pos4, dot4)

                result = self.client.write_register(
                    self.REG_TACHO_DIGITS_3_4,
                    new_3_4,
                    slave=self.slave_id
                )
                if result.isError():
                    return False

            # Позиция 5
            if pos5 is not None:
                if not 0 <= pos5 <= 9:
                    self.logger.error("Цифра должна быть в диапазоне 0-9")
                    return False

                current_5 = self._read_register(self.REG_TACHO_DIGIT_5) or 0
                new_5 = (pos5 & 0xF) << 12

                result = self.client.write_register(
                    self.REG_TACHO_DIGIT_5,
                    new_5,
                    slave=self.slave_id
                )
                if result.isError():
                    return False

            # Обновление локального состояния
            self._read_all_parameters()
            self.logger.info("Цифры тахометра обновлены")
            return True

        except Exception as e:
            self.logger.error(f"Ошибка установки цифр тахометра: {e}")
            return False

    def _update_tacho_register(self, current: int, digit1: int, dot1: bool, digit2: int, dot2: bool) -> int:
        """Обновление регистра тахометра для двух позиций"""
        value = current

        if digit1 is not None:
            if not 0 <= digit1 <= 9:
                raise ValueError("Цифра должна быть в диапазоне 0-9")
            value = (value & 0x0FFF) | ((digit1 & 0xF) << 12)

        if dot1 is not None:
            value = (value & 0xF0FF) | ((1 if dot1 else 0) << 8)

        if digit2 is not None:
            if not 0 <= digit2 <= 9:
                raise ValueError("Цифра должна быть в диапазоне 0-9")
            value = (value & 0xFF0F) | ((digit2 & 0xF) << 4)

        if dot2 is not None:
            value = (value & 0xFFF0) | (1 if dot2 else 0)

        return value

    def set_manovacuum(self, value: int) -> bool:
        """
        Установка значения мановакууметра 8
        """
        return self._set_instrument(self.REG_MANOVACUUM_8, value, "мановакууметра 8")

    def set_manometer(self, value: int) -> bool:
        """
        Установка значения манометра 14
        """
        return self._set_instrument(self.REG_MANOMETER_14, value, "манометра 14")

    def _set_instrument(self, register: int, value: int, name: str) -> bool:
        """Установка значения прибора"""
        if not 0 <= value <= 100:
            self.logger.error(f"Значение {name} должно быть в диапазоне 0-100")
            return False

        try:
            result = self.client.write_register(
                register,
                value,
                slave=self.slave_id
            )

            success = not result.isError()
            if success:
                self.logger.info(f"Значение {name} установлено: {value}")
                # Обновление локального состояния
                if register == self.REG_MANOVACUUM_8:
                    self.manovacuum_8 = value
                else:
                    self.manometer_14 = value
            else:
                self.logger.error(f"Ошибка установки {name}")

            return success

        except Exception as e:
            self.logger.error(f"Ошибка установки {name}: {e}")
            return False

    def _read_register(self, address: int) -> Optional[int]:
        """Чтение одиночного регистра"""
        try:
            result = self.client.read_holding_registers(address, count=1, slave=self.slave_id)
            if not result.isError() and not isinstance(result, ExceptionResponse):
                return result.registers[0]
        except Exception as e:
            self.logger.error(f"Ошибка чтения регистра {address}: {e}")
        return None

    def is_connected(self) -> bool:
        """Проверка соединения"""
        return self._connected and self.client is not None