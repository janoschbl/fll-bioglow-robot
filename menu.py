from pybricks.parameters import Button
from pybricks.tools import StopWatch, wait

import robot_config as config
from robot import MotionTimeout, ProgramAborted


PROGRAM_POSITIONS = [
    (x, y)
    for y in range(3)
    for x in range(5)
]

DEBUG_POSITIONS = [
    (0, 3),
    (4, 3),
    (0, 4),
    (4, 4),
]

INDICATOR_POS = (2, 3)
PROGRAM_BRIGHTNESS = 45
DEBUG_BRIGHTNESS = [45, 45, 75, 75]

# Zwei Kraftsensoren: Zeile 3 = Anbaumotoren, Zeile 4 = Fahrmotoren. Links
# und rechts in der Zeile zeigen die Richtung der Seite (hell = vorwärts,
# dunkel = rückwärts), Spalte 1 und 3 blinken, solange die Seite läuft.
DUAL_ROWS = {"attachment": 3, "drive": 4}
DUAL_FORWARD_LIGHT = 100
DUAL_REVERSE_LIGHT = 25
# Doppeltipp auf einen Sensor dreht die Richtung dieser Seite um.
TAP_MAX_MS = 220
DOUBLE_TAP_MS = 450


class Menu:
    def __init__(self, hub, robot, force_sensor=None, left_force_sensor=None):
        self.hub = hub
        self.robot = robot
        self.force_sensor = force_sensor
        self.left_force_sensor = left_force_sensor
        # Je Seite: Startzeit des Drucks, Zeit des letzten Tipps, laufender Motor.
        self.dual_state = {
            "left": {"pressed_at": None, "last_tap": None, "motor": None},
            "right": {"pressed_at": None, "last_tap": None, "motor": None},
        }

        self.program_slots = [None] * len(PROGRAM_POSITIONS)
        self.debug_slots = [None] * len(DEBUG_POSITIONS)

        self.running_program = None
        self.previous_buttons = set()
        self.active_debug_motor = None
        self.selected_menu_index = -1

        self.watch = StopWatch()
        self.debounce_time = 200
        self.last_action_time = 0

    def px(self, x, y, light):
        self.hub.display.pixel(y, x, light)

    def _next_free_slot(self, slots, label):
        for index, entry in enumerate(slots):
            if entry is None:
                return index + 1
        raise ValueError("No free " + label + " slots")

    def _register_entry(self, slots, entry, index, label):
        if index is None:
            index = self._next_free_slot(slots, label)

        if index < 1 or index > len(slots):
            raise ValueError(label + " index out of range")
        if slots[index - 1] is not None:
            raise ValueError(label + " slot already used")

        entry["number"] = index
        slots[index - 1] = entry
        return entry

    def program(self, index=None, name=None):
        def decorator(func):
            entry = {
                "name": name if name else func.__name__,
                "type": "function",
                "func": func,
            }
            self._register_entry(self.program_slots, entry, index, "Program")
            return func

        return decorator

    def register_motor_debug(self, motor, direction=1, index=None, name="Motor Debug"):
        entry = {
            "name": name,
            "type": "motor_debug",
            "motor": motor,
            "direction": direction,
        }
        self._register_entry(self.debug_slots, entry, index, "Debug")

    def register_dual_debug(self, kind, left_motor, right_motor, name=None):
        """Ein Motorpaar für zwei Kraftsensoren: E steuert links, F rechts.

        Mittlere Taste wechselt zwischen Anbau- und Fahrmotoren, Doppeltipp
        auf einen Sensor dreht die Richtung dieser Seite um.
        """
        entry = {
            "name": name if name else kind,
            "type": "dual_debug",
            "kind": kind,
            "motors": {"left": left_motor, "right": right_motor},
            "directions": {"left": 1, "right": 1},
            # Für den Richtungs-Indikator der Einzelansicht.
            "direction": 1,
        }
        slot = 1 if kind == "attachment" else 3
        self._register_entry(self.debug_slots, entry, slot, "Debug")

    def dual_mode(self):
        return self.force_sensor is not None and self.left_force_sensor is not None

    def build_entries(self):
        entries = []

        for index, entry in enumerate(self.program_slots):
            if entry is not None:
                entries.append({
                    "group": "program",
                    "slot_index": index,
                    "entry": entry,
                })

        for index, entry in enumerate(self.debug_slots):
            if entry is not None:
                entries.append({
                    "group": "debug",
                    "slot_index": index,
                    "entry": entry,
                })

        return entries

    def next_program_index(self, selected_menu_index):
        program_indexes = []

        for index, item in enumerate(self.build_entries()):
            if item["group"] == "program":
                program_indexes.append(index)

        if not program_indexes:
            return selected_menu_index
        if selected_menu_index not in program_indexes:
            return program_indexes[0]

        current = program_indexes.index(selected_menu_index)
        return program_indexes[(current + 1) % len(program_indexes)]

    def write_display(self):
        self.hub.display.off()
        entries = self.build_entries()
        selected = None

        if 0 <= self.selected_menu_index < len(entries):
            selected = entries[self.selected_menu_index]

        for index, entry in enumerate(self.program_slots):
            if entry is None:
                continue

            x, y = PROGRAM_POSITIONS[index]
            light = PROGRAM_BRIGHTNESS
            if selected and selected["group"] == "program" and selected["slot_index"] == index:
                light = 100
            self.px(x, y, light)

        for index, entry in enumerate(self.debug_slots):
            if entry is None:
                continue

            x, y = DEBUG_POSITIONS[index]
            light = DEBUG_BRIGHTNESS[index]
            if selected and selected["group"] == "debug" and selected["slot_index"] == index:
                light = 100
            self.px(x, y, light)

        if selected and selected["entry"]["type"] == "dual_debug":
            self.write_dual_display(selected["entry"])
            return

        indicator = 20
        if selected and selected["group"] == "debug":
            indicator = 80 if selected["entry"]["direction"] == 1 else 40

        self.px(INDICATOR_POS[0], INDICATOR_POS[1], indicator)

    def write_dual_display(self, entry):
        # Zeile des anderen Paars bleibt gedimmt sichtbar, damit man sieht,
        # wohin die mittlere Taste wechselt.
        for kind, y in DUAL_ROWS.items():
            if kind != entry["kind"]:
                self.px(0, y, 15)
                self.px(4, y, 15)

        y = DUAL_ROWS[entry["kind"]]
        blink = (self.watch.time() // 120) % 2 == 0
        for side, x, marker in (("left", 0, 1), ("right", 4, 3)):
            forward = entry["directions"][side] == 1
            self.px(x, y, DUAL_FORWARD_LIGHT if forward else DUAL_REVERSE_LIGHT)
            running = self.dual_state[side]["motor"] is not None
            self.px(marker, y, 60 if running and blink else 0)

    def initial_animation(self):
        size = 5

        while size > 0:
            start = (5 - size) // 2
            end = start + size

            for x in range(5):
                for y in range(5):
                    on_vertical = (x == start or x == end - 1) and start <= y < end
                    on_horizontal = (y == start or y == end - 1) and start <= x < end
                    self.px(x, y, 100 if on_vertical or on_horizontal else 0)

            wait(100)
            self.hub.display.off()
            size -= 2

        while not self.hub.imu.ready():
            self.px(2, 2, 100)
            wait(500)
            self.hub.display.off()
            wait(500)

        self.px(2, 2, 100)
        wait(100)
        self.hub.display.off()
        wait(100)

    def stop_active_debug_motor(self):
        if self.active_debug_motor is not None:
            self.robot.stop_attachment(self.active_debug_motor)
            self.active_debug_motor = None

    def _speed_from(self, sensor):
        try:
            force = max(0, min(10, sensor.force()))
            return 100 + int(force * force * 9)
        except Exception as error:
            config.protokolliere("FORCE_SENSOR_ERROR", str(error))
            return 200

    def stop_dual_motors(self):
        for state in self.dual_state.values():
            if state["motor"] is not None:
                self.robot.stop_attachment(state["motor"])
                state["motor"] = None
            state["pressed_at"] = None

    def update_dual_motors(self, entry):
        now = self.watch.time()
        sensors = {"left": self.left_force_sensor, "right": self.force_sensor}

        for side, sensor in sensors.items():
            state = self.dual_state[side]
            motor = entry["motors"][side]

            try:
                pressed = sensor.pressed()
            except Exception as error:
                config.protokolliere("FORCE_SENSOR_ERROR", side, str(error))
                pressed = False

            if pressed:
                if state["pressed_at"] is None:
                    state["pressed_at"] = now
                if state["motor"] is not None and state["motor"] is not motor:
                    self.robot.stop_attachment(state["motor"])
                motor.run(self._speed_from(sensor) * entry["directions"][side])
                state["motor"] = motor
                continue

            if state["pressed_at"] is not None:
                if now - state["pressed_at"] <= TAP_MAX_MS:
                    if state["last_tap"] is not None and now - state["last_tap"] <= DOUBLE_TAP_MS:
                        entry["directions"][side] *= -1
                        state["last_tap"] = None
                        config.protokolliere("DUAL_DIRECTION", entry["kind"], side, entry["directions"][side])
                    else:
                        state["last_tap"] = now
                else:
                    state["last_tap"] = None
                state["pressed_at"] = None

            if state["motor"] is not None:
                self.robot.stop_attachment(state["motor"])
                state["motor"] = None

    def switch_dual_pair(self, entries):
        current = entries[self.selected_menu_index]["entry"]
        for index, item in enumerate(entries):
            entry = item["entry"]
            if entry["type"] == "dual_debug" and entry is not current:
                self.stop_dual_motors()
                self.selected_menu_index = index
                return

    def update_debug_motor(self, selected_entry):
        if selected_entry is not None and selected_entry["type"] == "dual_debug":
            self.stop_active_debug_motor()
            self.update_dual_motors(selected_entry)
            return
        self.stop_dual_motors()

        if selected_entry is None or selected_entry["type"] != "motor_debug":
            self.stop_active_debug_motor()
            return
        if self.force_sensor is None:
            self.stop_active_debug_motor()
            return

        motor = selected_entry["motor"]
        direction = selected_entry["direction"]

        try:
            force_pressed = self.force_sensor.pressed()
        except Exception as error:
            config.protokolliere("FORCE_SENSOR_ERROR", str(error))
            self.stop_active_debug_motor()
            return

        if force_pressed:
            try:
                force = max(0, min(10, self.force_sensor.force()))
                speed = 100 + int(force * force * 9)
            except Exception as error:
                config.protokolliere("FORCE_SENSOR_ERROR", str(error))
                speed = 200

            if self.active_debug_motor is not None and self.active_debug_motor is not motor:
                self.stop_active_debug_motor()

            motor.run(speed * direction)
            self.active_debug_motor = motor
        elif self.active_debug_motor is motor:
            self.stop_active_debug_motor()
        else:
            self.robot.stop_attachment(motor)

    def run_selected_program(self, entry):
        self.stop_active_debug_motor()
        self.stop_dual_motors()
        self.robot.emergency_stop()
        self.robot.reset_drivebase_settings()

        self.running_program = entry
        self.robot.begin_program(entry["name"], entry.get("number", 0))
        self.hub.display.off()
        outcome = "success"

        try:
            entry["func"]()
        except ProgramAborted:
            outcome = "aborted"
            config.protokolliere("PROGRAM_ABORTED", entry["name"])
        except MotionTimeout as error:
            outcome = "timeout"
            config.protokolliere("PROGRAM_TIMEOUT", entry["name"], str(error))
        except Exception as error:
            outcome = "error"
            config.protokolliere("PROGRAM_ERROR", entry["name"], str(error))
        finally:
            self.robot.emergency_stop()
            self.robot.reset_drivebase_settings()
            try:
                self.robot.end_program(outcome)
            except Exception as error:
                config.protokolliere("TELEMETRY_SEND_ERROR", str(error))
            self.running_program = None
            self.previous_buttons = set(self.hub.buttons.pressed())
            self.hub.display.off()
            wait(150)

    def run(self):
        self.initial_animation()

        entries = self.build_entries()
        self.selected_menu_index = 0 if entries else -1
        self.previous_buttons = set(self.hub.buttons.pressed())
        self.write_display()

        config.protokolliere("DriveBase settings:")
        config.protokolliere(self.robot.drive_base.settings())

        while True:
            buttons = set(self.hub.buttons.pressed())
            new_buttons = buttons - self.previous_buttons
            current_time = self.watch.time()
            entries = self.build_entries()

            if entries:
                if not 0 <= self.selected_menu_index < len(entries):
                    self.selected_menu_index = 0

                if Button.LEFT in new_buttons and current_time - self.last_action_time > self.debounce_time:
                    self.selected_menu_index = (self.selected_menu_index - 1) % len(entries)
                    self.last_action_time = current_time
                elif Button.RIGHT in new_buttons and current_time - self.last_action_time > self.debounce_time:
                    self.selected_menu_index = (self.selected_menu_index + 1) % len(entries)
                    self.last_action_time = current_time
                elif Button.CENTER in new_buttons and current_time - self.last_action_time > self.debounce_time:
                    selected = entries[self.selected_menu_index]["entry"]
                    self.last_action_time = current_time

                    if selected["type"] == "function":
                        self.run_selected_program(selected)
                        self.selected_menu_index = self.next_program_index(self.selected_menu_index)
                        buttons = set(self.hub.buttons.pressed())
                    elif selected["type"] == "dual_debug":
                        self.switch_dual_pair(entries)
                    else:
                        selected["direction"] *= -1

                entries = self.build_entries()
                selected = entries[self.selected_menu_index]["entry"]
                self.update_debug_motor(selected)
            else:
                self.stop_active_debug_motor()
                self.stop_dual_motors()

            self.write_display()
            self.previous_buttons = buttons
            wait(10)
