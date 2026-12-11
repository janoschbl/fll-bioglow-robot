from pybricks.parameters import Button, Stop
from pybricks.tools import StopWatch, wait

from math import cos, pi, sin, sqrt
import robot_config as config

# --- Geradeausfahrt (straight): beide Raeder folgen einem gemeinsamen Weg-Zeit-Profil
# (Positionsregelung je Rad), der Gyro korrigiert nur langsam die Drift.
STRAIGHT_PID = {
    "v_cap": 800,       # mm/s: hoechste getestete Geschwindigkeit
    "acc": 1100,        # mm/s^2 Spitzenbeschleunigung (Sinus-Rampe)
    "dec": 1100,        # mm/s^2 Spitzenverzoegerung
    "kw": 25.0,         # 1/s: Positionsfehler -> Zusatzgeschwindigkeit
    "kdiff": 25.0,      # 1/s: Gleichlauf-Regelung der Raddifferenz
    "alpha": 0.1,       # Filter fuer Gyro-minus-Encoder-Drift (je Schleife)
    "motor_acc": 5000,  # deg/s^2: Motor-Beschleunigungslimit waehrend der Fahrt
    "final_speed": 120, # deg/s im Endanflug
    "tries": 3,         # max. Versuche im Endanflug
    "retry_tol": 1.0,   # mm: Endanflug fertig, wenn Strecke genau genug ...
    "retry_head": 0.25, # Grad: ... und Richtung genau genug
    "head_final_max": 2.0,  # Grad: max. Richtungskorrektur im Endanflug
    "max_lag": 40,      # mm: Rad hinkt so weit hinterher -> blockiert
    "loop_ms": 5,
}
STRAIGHT_DEG2RAD = 0.0174532925
STRAIGHT_RAD2DEG = 57.2957795


def _sclamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class ProgramAborted(Exception):
    """Signalisiert einen durch den Benutzer abgebrochenen Programmlauf."""

    pass


class MotionTimeout(Exception):
    """Signalisiert eine Bewegung, die ihr Zeitlimit überschritten hat."""

    pass


class Robot:
    def __init__(
        self,
        hub,
        drive_base,
        left_motor,
        right_motor,
        left_drive_motor,
        right_drive_motor,
    ):
        """Initialisiert die Robotersteuerung mit Hub, DriveBase und Motoren.

        :param hub: Pybricks-Hub mit Tasten- und Sensorschnittstellen.
        :param drive_base: Konfigurierte Pybricks-DriveBase.
        :param left_motor: Linker Anbaumotor.
        :param right_motor: Rechter Anbaumotor.
        :param left_drive_motor: Linker Fahrmotor.
        :param right_drive_motor: Rechter Fahrmotor.
        """
        self.hub = hub
        self.drive_base = drive_base
        self.left_motor = left_motor
        self.right_motor = right_motor
        self.left_drive_motor = left_drive_motor
        self.right_drive_motor = right_drive_motor

        self.attachment_motors = (left_motor, right_motor)
        self.drive_motors = (left_drive_motor, right_drive_motor)

        self.requested_stop = False
        self.previous_buttons = set()
        self.telemetry = None
        self.program_name = "run"
        self.program_number = 0

    def set_telemetry(self, telemetry):
        """Setzt den Empfänger für Lauf- und Bewegungsdaten.

        :param telemetry: Telemetrieobjekt oder ``None`` zum Deaktivieren.
        """
        self.telemetry = telemetry

    def begin_program(self, name="run", number=0):
        """Beginnt einen Programmlauf und setzt den Abbruchzustand zurück.

        Läuft schon eine Aufnahme aus einem früheren Programm, wird der
        Programmwechsel darin markiert.

        :param name: Name des Programms aus dem Menü.
        :param number: Nummer des Programms im Menü.
        """
        self.requested_stop = False
        self.previous_buttons = set(self.hub.buttons.pressed())
        self.program_name = name
        self.program_number = number
        self._telemetry_event("program", 0, number)

    def end_program(self, outcome="success"):
        """Beendet den Programmlauf.

        Eine laufende Aufnahme bleibt nach einem erfolgreichen Programm offen,
        damit sie über mehrere Programme reichen kann. Bricht ein Programm ab,
        wird sie mit diesem Ergebnis gesendet.

        :param outcome: Ergebnisbezeichnung des Programmlaufs.
        """
        if outcome == "success":
            self._telemetry_event("program", 1, self.program_number)
        elif self.telemetry_active():
            self.send_telemetry(outcome)
        self.requested_stop = False
        self.previous_buttons = set(self.hub.buttons.pressed())

    def start_telemetry(self, name=None, sample_ms=None):
        """Startet die Aufnahme von Messpunkten und Befehlen.

        Die Aufnahme läuft weiter, bis ``send_telemetry()`` sie sendet -- auch
        über mehrere Programme hinweg. Ein erneuter Aufruf beginnt von vorn.

        :param name: Name des Runs in der Code-Werkstatt; Standard ist der
            Name des laufenden Programms.
        :param sample_ms: Abstand der Messpunkte; Standard ist
            ``TELEMETRY_SAMPLE_MS``.
        """
        if not self.telemetry:
            return
        self.telemetry.begin(name or self.program_name, sample_ms)
        self._telemetry_event("program", 0, self.program_number)

    def send_telemetry(self, outcome="success"):
        """Beendet die Aufnahme und sendet sie an die Code-Werkstatt.

        Ohne laufende Aufnahme passiert nichts. Das Senden dauert etwa eine
        Sekunde je 3 KB; deshalb am besten erst am Ende des letzten Programms.

        :param outcome: Ergebnis des Runs: success, aborted, timeout oder error.
        """
        if self.telemetry_active():
            self._telemetry_event("program", 1, self.program_number)
            self.telemetry.finish_and_send(outcome)

    def telemetry_active(self):
        """Gibt zurück, ob gerade aufgezeichnet wird."""
        return bool(self.telemetry and self.telemetry.active)

    def _telemetry_tick(self):
        """Erfasst einen Telemetrie-Messpunkt, sofern Telemetrie aktiv ist."""
        if self.telemetry:
            self.telemetry.tick()

    def _telemetry_event(self, name, phase, value1=0, value2=0):
        """Erfasst ein Telemetrie-Ereignis.

        :param name: Name des Ereignisses.
        :param phase: Numerische Ereignisphase.
        :param value1: Erster Messwert.
        :param value2: Zweiter Messwert.
        """
        if self.telemetry:
            self.telemetry.event(name, phase, value1, value2)

    def should_stop(self):
        """Gibt zurück, ob ein Programmabbruch angefordert wurde.

        :return: ``True`` bei angefordertem Abbruch, sonst ``False``.
        """
        return self.requested_stop

    def check_abort(self):
        """Prüft die Mitteltaste und bricht den Programmlauf bei Bedarf ab.

        :raises ProgramAborted: Wenn ein Abbruch angefordert wurde.
        """
        buttons = set(self.hub.buttons.pressed())
        new_buttons = buttons - self.previous_buttons
        self.previous_buttons = buttons

        if Button.CENTER in new_buttons:
            self.requested_stop = True

        if self.requested_stop:
            raise ProgramAborted()

    def wait(self, milliseconds, step=config.MOTION_POLL_MS):
        """Wartet abbrechbar und aktualisiert währenddessen die Telemetrie.

        :param milliseconds: Gesamte Wartezeit in Millisekunden.
        :param step: Prüfintervall in Millisekunden.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        self._telemetry_event("wait", 0, milliseconds)
        elapsed = 0

        while elapsed < milliseconds:
            self.check_abort()
            self._telemetry_tick()
            part = min(step, milliseconds - elapsed)
            wait(part)
            elapsed += part
        self._telemetry_event("wait", 1, milliseconds)

    def stop_drive(self, include_motors=False):
        """Stoppt die DriveBase und optional zusätzlich ihre Fahrmotoren.

        :param include_motors: Stoppt bei ``True`` auch beide Fahrmotoren direkt.
        """
        try:
            self.drive_base.stop()
        except Exception as error:
            config.protokolliere("STOP_ERROR drive_base", str(error))

        if include_motors:
            for motor in self.drive_motors:
                try:
                    motor.stop()
                except Exception as error:
                    config.protokolliere("STOP_ERROR drive_motor", str(error))

    def brake_drive(self):
        """Beendet den DriveBase-Regler und bremst beide Fahrmotoren sofort."""
        self.stop_drive()
        for motor in self.drive_motors:
            try:
                motor.brake()
            except Exception as error:
                config.protokolliere("BRAKE_ERROR drive_motor", str(error))

    def stop_attachment(self, motor):
        """Stoppt einen Anbaumotor.

        :param motor: Zu stoppender Pybricks-Motor.
        """
        try:
            motor.stop()
        except Exception as error:
            config.protokolliere("STOP_ERROR attachment", str(error))

    def stop_attachments(self):
        """Stoppt beide konfigurierten Anbaumotoren."""
        for motor in self.attachment_motors:
            self.stop_attachment(motor)

    def emergency_stop(self):
        """Stoppt DriveBase, Fahrmotoren und Anbaumotoren sofort."""
        self.stop_drive(include_motors=True)
        self.stop_attachments()

    def set_drivebase_settings(
        self,
        straight_speed=None,
        straight_acceleration=None,
        turn_rate=None,
        turn_acceleration=None,
    ):
        """Ändert ausgewählte DriveBase-Einstellungen.

        :param straight_speed: Geradeausgeschwindigkeit in Millimetern pro Sekunde.
        :param straight_acceleration: Geradeausbeschleunigung in Millimetern pro Quadratsekunde.
        :param turn_rate: Drehrate in Grad pro Sekunde.
        :param turn_acceleration: Drehbeschleunigung in Grad pro Quadratsekunde.
        """
        current = self.drive_base.settings()

        self.drive_base.settings(
            current[0] if straight_speed is None else straight_speed,
            current[1] if straight_acceleration is None else straight_acceleration,
            current[2] if turn_rate is None else turn_rate,
            current[3] if turn_acceleration is None else turn_acceleration,
        )
        self._telemetry_event("settings", 1)

    def reset_drivebase_settings(self):
        """Setzt die DriveBase auf die Standardwerte aus ``robot_config`` zurück."""
        self.drive_base.settings(*config.DEFAULT_DRIVEBASE_SETTINGS)
        self._configure_heading_tolerance()

    def _configure_heading_tolerance(self):
        """Konfiguriert die zulässige Winkelabweichung der DriveBase."""
        try:
            speed_tolerance, _ = self.drive_base.heading_control.target_tolerances()
            self.drive_base.heading_control.target_tolerances(
                speed_tolerance,
                config.TURN_POSITION_TOLERANCE_DEG,
            )
        except (AttributeError, OSError, TypeError) as error:
            config.protokolliere("TURN_TOLERANCE_UNAVAILABLE", str(error))

    def set_gyro_use(self, value):
        """Aktiviert oder deaktiviert die Gyro-Regelung der DriveBase.

        :param value: ``True`` aktiviert die Gyro-Regelung.
        """
        self.drive_base.use_gyro(value)
        if value:
            self._configure_heading_tolerance()
        self._telemetry_event("gyro", 1, 1 if value else 0)

    def reset_heading(self, angle=0):
        """Setzt die Fahrtrichtung neu, ohne den Streckenzähler zu verändern.

        :param angle: Neuer absoluter Richtungswert in Grad.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        self.check_abort()
        distance = self.drive_base.distance()
        self.drive_base.reset(distance=distance, angle=angle)
        self._telemetry_event("reset_heading", 1, angle)

    def _reset_drive_control(self):
        """Verwirft alte Fahrziele, ohne Weg oder Richtung zu veraendern."""
        distance = self.drive_base.distance()
        angle = self.drive_base.angle()
        self.drive_base.reset(distance=distance, angle=angle)

    # --- Bewegungen als Schritte ---------------------------------------------
    # Jede Bewegung ist ein Generator (``_..._steps``): Er startet die Bewegung,
    # liefert per ``yield`` die nächste Wartezeit in Millisekunden und gibt am
    # Ende sein Ergebnis zurück. Die normalen Methoden führen ihn allein aus,
    # ``multitask`` führt mehrere abwechselnd aus. Dadurch verhalten sich eine
    # Methode und ihre ``..._task``-Variante genau gleich.

    def _run(self, steps):
        """Führt einen Bewegungsgenerator allein bis zum Ende aus.

        :param steps: Generator einer Bewegung.
        :return: Ergebnis der Bewegung.
        """
        try:
            while True:
                wait(next(steps))
        except StopIteration as end:
            return end.args[0] if end.args else None

    def _pause_steps(self, milliseconds):
        """Wartet abbrechbar innerhalb einer Bewegung.

        :param milliseconds: Wartezeit in Millisekunden.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        timer = StopWatch()
        while timer.time() < milliseconds:
            self.check_abort()
            self._telemetry_tick()
            yield config.MOTION_POLL_MS

    def straight_task(self, distance, then=Stop.HOLD, timeout_ms=None, precise=False):
        """Erstellt eine Geradeausaufgabe für ``multitask``.

        Parameter wie bei ``straight``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return ("drive", None, self._straight_steps, (distance, then, timeout_ms, precise))

    def turn_task(
        self,
        angle,
        then=Stop.HOLD,
        timeout_ms=None,
        absolute=False,
        precise=True,
        stall_ms=None,
    ):
        """Erstellt eine Drehaufgabe für ``multitask``.

        Parameter wie bei ``turn``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return (
            "drive",
            None,
            self._turn_steps,
            (angle, then, timeout_ms, absolute, precise, stall_ms),
        )

    def turn_to_task(self, heading, then=Stop.HOLD, timeout_ms=None, precise=True, stall_ms=None):
        """Erstellt eine Drehaufgabe auf einen absoluten Gyro-Zielwinkel.

        Parameter wie bei ``turn_to``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return self.turn_task(heading, then, timeout_ms, True, precise, stall_ms)

    def arc_task(
        self,
        radius,
        angle=None,
        distance=None,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Erstellt eine Kreisbogenaufgabe für ``multitask``.

        Parameter wie bei ``arc``.

        :return: Aufgabenbeschreibung für ``multitask``.
        :raises ValueError: Wenn kein oder mehr als ein Ziel angegeben wurde.
        """
        _check_arc_target(angle, distance, radius)
        return (
            "drive",
            None,
            self._arc_steps,
            (radius, angle, distance, then, timeout_ms, stall_ms),
        )

    def motor_angle_task(
        self,
        motor,
        speed,
        angle,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Erstellt eine Motorwinkelaufgabe für ``multitask``.

        Parameter wie bei ``motor_angle``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return (
            "motor",
            motor,
            self._motor_angle_steps,
            (motor, speed, angle, then, timeout_ms, stall_ms),
        )

    def motor_target_task(
        self,
        motor,
        speed,
        target,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Erstellt eine Motorzielaufgabe für ``multitask``.

        Parameter wie bei ``motor_target``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return (
            "motor",
            motor,
            self._motor_target_steps,
            (motor, speed, target, then, timeout_ms, stall_ms),
        )

    def motor_time_task(
        self,
        motor,
        speed,
        time,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Erstellt eine Motorzeitaufgabe für ``multitask``.

        Parameter wie bei ``motor_time``.

        :return: Aufgabenbeschreibung für ``multitask``.
        """
        return (
            "motor",
            motor,
            self._motor_time_steps,
            (motor, speed, time, then, timeout_ms, stall_ms),
        )

    def motor_until_stalled_task(
        self,
        motor,
        speed=300,
        then=Stop.COAST,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Erstellt eine Aufgabe, die einen Motor bis zur Blockade dreht.

        Parameter wie bei ``motor_until_stalled``.

        :return: Aufgabenbeschreibung für ``multitask``.
        :raises ValueError: Wenn ``speed`` gleich null ist.
        """
        if speed == 0:
            raise ValueError("motor_until_stalled needs a non-zero speed")
        return (
            "motor",
            motor,
            self._motor_until_stalled_steps,
            (motor, speed, then, timeout_ms, stall_ms),
        )

    def multitask(self, *tasks):
        """Führt mehrere Fahr- und Motoraufgaben gleichzeitig aus.

        Jede Aufgabe endet für sich: Überschreitet eine ihr Zeitlimit oder
        blockiert ihr Motor, wird nur sie gestoppt, die anderen laufen weiter.
        Erlaubt sind eine Fahraufgabe (straight, turn, turn_to, arc) und je
        Motor eine Motoraufgabe.

        :param tasks: Mit den ``..._task``-Methoden erstellte Aufgaben.
        :return: ``True``, wenn alle Aufgaben ihr Ziel erreicht haben, sonst ``False``.
        :raises ValueError: Wenn eine Aufgabenbeschreibung ungültig ist.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        if not tasks:
            raise ValueError("multitask needs at least one task")

        drive_task_seen = False
        attachment_motors = []
        for task in tasks:
            if (
                not isinstance(task, tuple)
                or len(task) != 4
                or task[0] not in ("drive", "motor")
            ):
                raise ValueError("invalid multitask task")
            if task[0] == "drive":
                if drive_task_seen:
                    raise ValueError("multitask accepts only one drive task")
                drive_task_seen = True
            else:
                if task[1] in attachment_motors:
                    raise ValueError("a motor can only have one task")
                attachment_motors.append(task[1])

        self.check_abort()
        running = []
        success = True

        try:
            for task in tasks:
                running.append([task[2](*task[3]), 0])

            while running:
                for item in running[:]:
                    try:
                        item[1] = next(item[0])
                    except StopIteration as end:
                        running.remove(item)
                        result = end.args[0] if end.args else None
                        if result is False or result is None:
                            success = False
                if running:
                    wait(min(item[1] for item in running))
        except BaseException:
            # Abbruch oder Fehler: alle noch laufenden Aufgaben aufräumen.
            for item in running:
                try:
                    item[0].close()
                except Exception as error:
                    config.protokolliere("MULTITASK_CLOSE_ERROR", str(error))
            raise

        return success

    def _watch_steps(
        self,
        done,
        position,
        timeout_ms,
        min_progress,
        stall_ms=0,
        stall_progress=0,
    ):
        """Überwacht eine laufende Bewegung bis zum Ende.

        :param done: Funktion, die den Abschlusszustand liefert.
        :param position: Funktion, die die aktuelle Position liefert.
        :param timeout_ms: Maximale Dauer in Millisekunden.
        :param min_progress: Weg, ab dem ``done`` sicher zur neuen Bewegung gehört.
        :param stall_ms: So lange darf sich die Position nicht um
            ``stall_progress`` ändern, bevor die Bewegung als blockiert gilt;
            0 schaltet die Prüfung ab.
        :param stall_progress: Kleinste Positionsänderung, die als Bewegung zählt.
        :return: ``"done"``, ``"stalled"`` oder ``"timeout"``.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        timer = StopWatch()
        start = position()
        last_position = start
        last_move_ms = 0
        armed = False
        saw_not_done = False

        while True:
            self.check_abort()
            self._telemetry_tick()

            now = timer.time()
            current = position()
            done_state = done()
            if not done_state:
                saw_not_done = True

            if not armed and (
                abs(current - start) >= min_progress
                or (
                    now >= config.MOTION_START_GUARD_MS
                    and (min_progress <= 0 or saw_not_done)
                )
            ):
                armed = True

            if armed and done_state:
                return "done"

            if abs(current - last_position) >= stall_progress:
                last_position = current
                last_move_ms = now
            elif stall_ms and now - last_move_ms >= stall_ms:
                # Steht still: fertig, wenn auch die Bewegung als beendet gilt.
                return "done" if done_state else "stalled"

            if now >= timeout_ms:
                return "timeout"

            yield config.MOTION_POLL_MS

    def straight(self, distance, then=Stop.HOLD, timeout_ms=None, precise=False):
        """Faehrt eine relative Strecke praezise und moeglichst gerade.

        Beide Fahrmotoren folgen per Positionsregelung demselben Weg-Zeit-Profil
        (Sinus-Rampen), die Richtung wird ueber die Raddifferenz gehalten und
        der Gyro korrigiert langsam die Encoder-Drift. Zum Schluss bringt ein
        Endanflug Strecke und Richtung gemeinsam aufs Ziel.

        :param distance: Strecke in Millimetern; negative Werte fahren rueckwaerts.
        :param then: Motorverhalten nach Abschluss der Bewegung.
        :param timeout_ms: Maximale Dauer in Millisekunden oder None.
        :param precise: Bei True ist das Zeitlimit deaktiviert; Gyro, Gleichlauf
            und Endanflug bleiben aktiv. Bei False gilt timeout_ms.
        :return: True nach erfolgreichem Abschluss, False bei Zeitlimit oder Blockade.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self._run(self._straight_steps(distance, then, timeout_ms, precise))

    def _straight_steps(self, distance, then, timeout_ms, precise):
        """Schritte von ``straight``."""
        self.check_abort()
        self._telemetry_event("straight", 0, distance)
        if distance == 0:
            self._telemetry_event("straight", 1, distance)
            return True
        self.stop_drive()
        q = STRAIGHT_PID
        timeout_ms = config.DRIVE_TIMEOUT_MS if timeout_ms is None else timeout_ms
        use_timeout = not precise
        timed_out = False
        left = self.left_drive_motor
        right = self.right_drive_motor
        mm_deg = 3.14159265 * config.WHEEL_DIAMETER_MM / 360
        track = config.AXLE_TRACK_MM
        half = track / 2 * STRAIGHT_DEG2RAD

        try:
            straight_speed = abs(self.drive_base.settings()[0])
        except (AttributeError, OSError, TypeError):
            straight_speed = config.DEFAULT_STRAIGHT_SPEED

        # Profil: Sinus-Rampen mit Haltephase
        total = abs(distance)
        top = _sclamp(straight_speed, 50, q["v_cap"])
        acc = q["acc"]
        dec = q["dec"]
        kk = pi / 4 * (1 / acc + 1 / dec)
        if kk * top * top > total:
            top = sqrt(total / kk)
        t_acc = pi * top / (2 * acc)
        t_dec = pi * top / (2 * dec)
        s_acc = top * t_acc / 2
        t_cruise = max(0, (total - s_acc - top * t_dec / 2) / top)
        t_end = t_acc + t_cruise + t_dec
        t_end_ms = t_end * 1000

        saved_limits = []
        saved_tol = []
        for motor in (left, right):
            speed_lim, acc_lim, torque_lim = motor.control.limits()
            saved_limits.append((speed_lim, acc_lim, torque_lim))
            motor.control.limits(speed_lim, max(acc_lim, q["motor_acc"]), torque_lim)
            speed_tol, pos_tol = motor.control.target_tolerances()
            saved_tol.append((speed_tol, pos_tol))
            motor.control.target_tolerances(speed_tol, 1)

        timer = StopWatch()
        try:
            lm = left.angle() * mm_deg
            rm = right.angle() * mm_deg
            c0 = (lm + rm) / 2
            target = c0 + distance
            span = distance
            heading_goal = self.hub.imu.heading()
            drift = heading_goal - (lm - rm) / track * STRAIGHT_RAD2DEG
            kw = q["kw"]
            kd = q["kdiff"]
            alpha = q["alpha"]
            config.protokolliere("STRAIGHT_START", "distance", distance, "speed", top,
                  "heading", heading_goal, "timeout_ms", timeout_ms, "precise", precise)

            while True:
                self.check_abort()
                self._telemetry_tick()
                tm = timer.time()
                t = tm / 1000
                if t < t_acc:
                    s = top / 2 * (t - t_acc / pi * sin(pi * t / t_acc))
                    v = top / 2 * (1 - cos(pi * t / t_acc))
                elif t < t_acc + t_cruise:
                    s = s_acc + top * (t - t_acc)
                    v = top
                elif t < t_end:
                    u = t - t_acc - t_cruise
                    s = s_acc + top * t_cruise + top / 2 * (u + t_dec / pi * sin(pi * u / t_dec))
                    v = top / 2 * (1 + cos(pi * u / t_dec))
                else:
                    s = total
                    v = 0
                lm = left.angle() * mm_deg
                rm = right.angle() * mm_deg
                heading = self.hub.imu.heading()
                drift += alpha * ((heading - (lm - rm) / track * STRAIGHT_RAD2DEG) - drift)
                delta = (heading_goal - drift) * half
                c = c0 + span * s / total
                vc = v * span / total
                err_l = c + delta - lm
                err_r = c - delta - rm
                em = c - (lm + rm) / 2
                ed = delta - (lm - rm) / 2
                left.run((vc + kw * em + kd * ed) / mm_deg)
                right.run((vc + kw * em - kd * ed) / mm_deg)

                if max(abs(err_l), abs(err_r)) > q["max_lag"]:
                    self.brake_drive()
                    config.protokolliere("STRAIGHT_BLOCKED", "ms", tm, "err_l", err_l, "err_r", err_r)
                    raise MotionTimeout("straight blocked")
                if tm >= t_end_ms:
                    break
                if use_timeout and tm > timeout_ms:
                    self.brake_drive()
                    config.protokolliere("STRAIGHT_TIMEOUT", "ms", tm, "target", target)
                    raise MotionTimeout("straight timed out")
                yield q["loop_ms"]

            # Endanflug: Strecke und Richtung gemeinsam aufs Ziel
            for attempt in range(1, q["tries"] + 1):
                herr = heading_goal - self.hub.imu.heading()
                here = (left.angle() + right.angle()) * 0.5 * mm_deg
                dlt = (target - here) / mm_deg
                sh = _sclamp(herr, -q["head_final_max"], q["head_final_max"]) * half / mm_deg
                if attempt > 1 and abs(dlt) + abs(sh) < 1.2:
                    break  # kleiner als die Encoder-Aufloesung (1 Grad): nicht mehr korrigierbar
                left.run_target(q["final_speed"], left.angle() + dlt + sh, Stop.HOLD, False)
                right.run_target(q["final_speed"], right.angle() + dlt - sh, Stop.HOLD, False)
                settle = StopWatch()
                while settle.time() < 300:
                    self.check_abort()
                    self._telemetry_tick()
                    if settle.time() > 60 and abs(left.speed()) < 15 and abs(right.speed()) < 15:
                        break
                    yield q["loop_ms"]
                here = (left.angle() + right.angle()) * 0.5 * mm_deg
                herr = heading_goal - self.hub.imu.heading()
                config.protokolliere("STRAIGHT_SETTLE", attempt, "err_mm", here - target, "herr", herr, "ms", settle.time())
                if abs(here - target) <= q["retry_tol"] and abs(herr) <= q["retry_head"]:
                    break

            if then == Stop.BRAKE:
                left.brake()
                right.brake()
            elif then != Stop.HOLD:
                left.stop()
                right.stop()
            here = (left.angle() + right.angle()) * 0.5 * mm_deg
            config.protokolliere("STRAIGHT_DONE", "ms", timer.time(), "error_mm", here - target,
                  "heading_err", heading_goal - self.hub.imu.heading())
        except MotionTimeout:
            # Blockade oder Zeitlimit beendet nur diese Fahrt, nicht das Programm.
            self.stop_drive()
            self._telemetry_event("straight", 2, distance)
            timed_out = True
        except BaseException:
            # Abbruch durch den Benutzer oder durch multitask.
            self.stop_drive()
            self._telemetry_event("straight", 2, distance)
            raise
        finally:
            for motor, lim, tol in zip((left, right), saved_limits, saved_tol):
                motor.control.limits(lim[0], lim[1], lim[2])
                motor.control.target_tolerances(tol[0], tol[1])

        self._reset_drive_control()
        if timed_out:
            return False
        self._telemetry_event("straight", 1, distance)
        return True

    def _turn_once_steps(
        self,
        angle,
        then,
        timeout_ms,
        absolute,
        target_angle,
        stall_ms,
    ):
        """Führt einen überwachten Pybricks-Drehbefehl bis zum Zielwinkel aus.

        :param angle: An die DriveBase übergebener Drehwinkel in Grad.
        :param then: Motorverhalten nach Abschluss des Drehbefehls.
        :param timeout_ms: Maximale Dauer in Millisekunden.
        :param absolute: Verwendet bei ``True`` einen absoluten Drehbefehl.
        :param target_angle: Zu überwachender absoluter Gyro-Zielwinkel.
        :param stall_ms: Zeit ohne Drehfortschritt bis zur Blockade; 0 = aus.
        :return: Quelle des erkannten Bewegungsabschlusses.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        :raises MotionTimeout: Bei Zeitlimit oder Blockade.
        """
        self.stop_drive()
        start_angle = self.drive_base.angle()
        direction = 1 if target_angle >= start_angle else -1

        if absolute:
            self.drive_base.turn(angle, then=then, wait=False, absolute=True)
        else:
            self.drive_base.turn(angle, then=then, wait=False)

        timer = StopWatch()
        next_log = 0
        armed = False
        saw_not_done = False
        last_angle = start_angle
        last_progress_ms = 0

        config.protokolliere(
            "TURN_START",
            "start", start_angle,
            "target", target_angle,
            "command", angle,
            "absolute", absolute,
            "timeout_ms", timeout_ms,
        )

        while True:
            self.check_abort()
            self._telemetry_tick()

            elapsed = timer.time()
            current_angle = self.drive_base.angle()
            error = target_angle - current_angle
            remaining = error * direction
            done_state = self.drive_base.done()
            progress = abs(current_angle - start_angle)

            if not done_state:
                saw_not_done = True
            if not armed and (
                progress >= config.MOTION_MIN_PROGRESS_DEG
                or (
                    elapsed >= config.MOTION_START_GUARD_MS
                    and saw_not_done
                )
            ):
                armed = True
                config.protokolliere("TURN_ARMED", "ms", elapsed, "progress", progress)

            if elapsed >= next_log:
                config.protokolliere(
                    "TURN_STATUS",
                    "ms", elapsed,
                    "angle", current_angle,
                    "target", target_angle,
                    "error", error,
                    "done", done_state,
                    "armed", armed,
                )
                next_log = elapsed + config.TURN_LOG_INTERVAL_MS

            in_target = armed and remaining <= config.TURN_BRAKE_LEAD_DEG
            if in_target:
                config.protokolliere(
                    "TURN_TARGET_REACHED",
                    "ms", elapsed,
                    "angle", current_angle,
                    "error", error,
                    "remaining", remaining,
                    "brake_lead", config.TURN_BRAKE_LEAD_DEG,
                )
                self.brake_drive()
                config.protokolliere(
                    "TURN_DONE",
                    "ms", elapsed,
                    "angle", self.drive_base.angle(),
                    "error", target_angle - self.drive_base.angle(),
                    "source", "measured_angle_brake",
                )
                return "measured_angle"

            if armed and done_state:
                config.protokolliere(
                    "TURN_SEGMENT_DONE",
                    "ms", elapsed,
                    "angle", current_angle,
                    "error", error,
                    "source", "pybricks",
                )
                return "pybricks"

            if abs(current_angle - last_angle) >= config.SMOOTH_TURN_STALL_PROGRESS_DEG:
                last_angle = current_angle
                last_progress_ms = elapsed
            elif stall_ms and elapsed - last_progress_ms >= stall_ms:
                raise MotionTimeout("turn made no progress")

            if elapsed >= timeout_ms:
                config.protokolliere(
                    "TURN_TIMEOUT",
                    "ms", elapsed,
                    "angle", current_angle,
                    "target", target_angle,
                    "error", error,
                    "done", done_state,
                    "progress", progress,
                )
                raise MotionTimeout("turn timed out")

            yield config.MOTION_POLL_MS

    def _turn_one_pass_steps(self, angle, absolute, timeout_ms, stall_ms):
        """Dreht einmalig mit Gyro-Rückmeldung und angepasstem Geschwindigkeitsprofil."""
        self.check_abort()
        self.drive_base.brake()
        start = self.drive_base.angle()
        target = angle if absolute else start + angle
        delta = target - start
        if abs(delta) <= config.SMOOTH_TURN_ACCEPT_DEG:
            return True

        direction = 1 if delta > 0 else -1
        max_rate = (config.SMOOTH_TURN_SHORT_MAX_RATE
                    if abs(delta) <= config.SMOOTH_TURN_SHORT_LIMIT_DEG
                    else config.SMOOTH_TURN_MAX_RATE)
        limit_ms = config.DRIVE_TIMEOUT_MS if timeout_ms is None else timeout_ms
        timer = StopWatch()
        last_progress_ms = 0
        last_angle = start
        next_log_ms = 0
        self._telemetry_event("turn", 0, angle)
        config.protokolliere("SMOOTH_TURN_START", "start", start, "target", target,
              "max_rate", max_rate)

        try:
            while True:
                self.check_abort()
                self._telemetry_tick()
                now = timer.time()
                state = self.drive_base.state()
                heading = self.drive_base.angle()
                rate = max(0, state[3] * direction)
                remaining = (target - heading) * direction

                if abs(heading - last_angle) >= config.SMOOTH_TURN_STALL_PROGRESS_DEG:
                    last_angle = heading
                    last_progress_ms = now

                # Reaktionsweg und Bremsweg aus der gemessenen Drehrate schätzen.
                stop_lead = (config.SMOOTH_TURN_STOP_OFFSET_DEG
                             + rate * config.SMOOTH_TURN_STOP_DELAY_MS / 1000
                             + rate * rate / (2 * config.SMOOTH_TURN_BRAKE_DECEL))
                if remaining <= stop_lead:
                    self.drive_base.brake()
                    yield from self._pause_steps(config.SMOOTH_TURN_SETTLE_MS)
                    settle_timer = StopWatch()
                    stable_since = None
                    while True:
                        self.check_abort()
                        self._telemetry_tick()
                        settle_now = settle_timer.time()
                        settle_rate = abs(self.drive_base.state()[3])
                        if settle_rate <= config.SMOOTH_TURN_STOP_RATE_DEG_S:
                            if stable_since is None:
                                stable_since = settle_now
                            elif settle_now - stable_since >= config.SMOOTH_TURN_STOP_STABLE_MS:
                                break
                        else:
                            stable_since = None
                        if settle_now >= config.SMOOTH_TURN_SETTLE_TIMEOUT_MS:
                            raise MotionTimeout("smooth turn did not settle after braking")
                        yield config.MOTION_POLL_MS
                    final = self.drive_base.angle()
                    error = target - final
                    brake_travel = (final - heading) * direction
                    config.protokolliere("SMOOTH_TURN_DONE", "ms", timer.time(),
                          "target", target, "final", final, "error", error,
                          "stop_rate", rate, "brake_angle", heading,
                          "brake_travel", brake_travel, "brake_lead", stop_lead,
                          "settle_ms", config.SMOOTH_TURN_SETTLE_MS + settle_timer.time(),
                          "settle_rate", settle_rate)
                    if abs(error) > config.SMOOTH_TURN_ACCEPT_DEG:
                        config.protokolliere("SMOOTH_TURN_ACCURACY_WARNING", error)
                    self._telemetry_event("turn", 1, angle)
                    return True

                if now >= limit_ms:
                    raise MotionTimeout("smooth turn timed out")
                if stall_ms and now - last_progress_ms >= stall_ms:
                    raise MotionTimeout("smooth turn made no progress")

                approach = remaining - stop_lead
                profile_rate = (2 * config.SMOOTH_TURN_DECEL * approach) ** 0.5
                command_rate = min(max_rate,
                                   max(config.SMOOTH_TURN_MIN_RATE, profile_rate))
                self.drive_base.drive(0, direction * command_rate)

                if config.SMOOTH_TURN_DEBUG and now >= next_log_ms:
                    config.protokolliere("SMOOTH_TURN_STATUS", "ms", now, "heading", heading,
                          "remaining", remaining, "rate", rate,
                          "command_rate", command_rate)
                    next_log_ms = now + config.TURN_LOG_INTERVAL_MS
                yield config.MOTION_POLL_MS
        except BaseException:
            self.drive_base.brake()
            self._telemetry_event("turn", 2, angle)
            raise

    def turn(
        self,
        angle,
        then=Stop.HOLD,
        timeout_ms=None,
        absolute=False,
        precise=True,
        stall_ms=None,
    ):
        """Dreht relativ oder absolut mit einem geregelten Ein-Pass-Profil.

        :param angle: Relativer Drehwinkel oder absoluter Zielwinkel in Grad.
        :param then: Motorverhalten nach Abschluss einer unpräzisen Drehung.
        :param timeout_ms: Maximale Dauer der Drehung in Millisekunden.
        :param absolute: Interpretiert ``angle`` bei ``True`` als absoluten Zielwinkel.
        :param precise: Verwendet die kontinuierliche Ein-Pass-Drehung.
        :param stall_ms: So lange darf sich der Gyro-Winkel nicht ändern, bevor
            die Drehung als blockiert endet. ``None`` nimmt
            ``SMOOTH_TURN_STALL_MS``, 0 schaltet die Prüfung ab.
        :return: ``True`` nach erfolgreichem Abschluss, ``False`` bei Zeitlimit
            oder Blockade; das Programm läuft weiter.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self._run(
            self._turn_steps(angle, then, timeout_ms, absolute, precise, stall_ms)
        )

    def _turn_steps(self, angle, then, timeout_ms, absolute, precise, stall_ms):
        """Schritte von ``turn``."""
        if stall_ms is None:
            stall_ms = config.SMOOTH_TURN_STALL_MS

        if precise:
            try:
                return (
                    yield from self._turn_one_pass_steps(angle, absolute, timeout_ms, stall_ms)
                )
            except MotionTimeout as error:
                self.stop_drive()
                config.protokolliere("TURN_TIMEOUT_SKIPPED", str(error))
                return False

        self.check_abort()
        self._telemetry_event("turn", 0, angle)
        self.stop_drive()

        start_angle = self.drive_base.angle()
        target_angle = angle if absolute else start_angle + angle

        config.protokolliere(
            "TURN_REQUEST",
            "angle", angle,
            "start", start_angle,
            "target", target_angle,
            "absolute", absolute,
            "precise", precise,
        )

        try:
            yield from self._turn_once_steps(
                angle,
                then,
                config.DRIVE_TIMEOUT_MS if timeout_ms is None else timeout_ms,
                absolute,
                target_angle,
                stall_ms,
            )
        except MotionTimeout as error:
            self.stop_drive()
            self._telemetry_event("turn", 2, angle)
            config.protokolliere("TURN_TIMEOUT_SKIPPED", str(error))
            return False
        except BaseException:
            self.stop_drive()
            self._telemetry_event("turn", 2, angle)
            raise

        config.protokolliere(
            "TURN_FINISH",
            "target", target_angle,
            "angle", self.drive_base.angle(),
        )
        self._telemetry_event("turn", 1, angle)
        return True

    def turn_to(self, heading, then=Stop.HOLD, timeout_ms=None, precise=True, stall_ms=None):
        """Dreht auf einen absoluten Gyro-Zielwinkel.

        :param heading: Absoluter Zielwinkel in Grad.
        :param then: Motorverhalten nach Abschluss einer unpräzisen Drehung.
        :param timeout_ms: Maximale Dauer der Drehung in Millisekunden.
        :param precise: Verwendet die kontinuierliche Ein-Pass-Drehung.
        :param stall_ms: Zeit ohne Drehfortschritt bis zur Blockade, wie bei ``turn``.
        :return: ``True`` nach erfolgreichem Abschluss, ``False`` bei Zeitlimit
            oder Blockade; das Programm läuft weiter.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self.turn(
            heading,
            then=then,
            timeout_ms=timeout_ms,
            absolute=True,
            precise=precise,
            stall_ms=stall_ms,
        )

    def arc(
        self,
        radius,
        angle=None,
        distance=None,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Fährt einen Kreisbogen mit Winkel- oder Streckenziel in einem Zug.

        Wie ``turn``: Die Fahrt wird über den Gyro geregelt, vor dem Ziel
        langsamer und bremst einmal, ohne langsam nachzukorrigieren. Die
        Vorwärtsfahrt folgt dabei dem gemessenen Drehfortschritt, damit der
        Roboter auch bei Radschlupf auf dem Kreis bleibt.

        :param radius: Kurvenradius in Millimetern; negativ dreht nach links,
            0 dreht mit ``angle`` auf der Stelle wie ``turn``.
        :param angle: Optionaler relativer Bogenwinkel in Grad; negativ fährt rückwärts.
        :param distance: Optionale relative Bogenstrecke in Millimetern.
        :param then: ``Stop.COAST`` lässt die Räder nach dem Halt frei laufen,
            sonst bleibt der Roboter gebremst stehen.
        :param timeout_ms: Maximale Dauer in Millisekunden oder ``None``.
        :param stall_ms: So lange darf der Bogen keinen Fortschritt machen,
            bevor er als blockiert endet. ``None`` nimmt ``DRIVE_STALL_MS``, 0
            schaltet die Prüfung ab.
        :return: ``True`` nach erfolgreichem Abschluss, ``False`` bei Zeitlimit
            oder Blockade; das Programm läuft weiter.
        :raises ValueError: Wenn kein oder mehr als ein Ziel angegeben wurde
            oder der Radius 0 mit ``distance`` kommt.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        _check_arc_target(angle, distance, radius)
        return self._run(
            self._arc_steps(radius, angle, distance, then, timeout_ms, stall_ms)
        )

    def _arc_steps(self, radius, angle, distance, then, timeout_ms, stall_ms):
        """Schritte von ``arc``."""
        if stall_ms is None:
            stall_ms = config.DRIVE_STALL_MS
        try:
            return (
                yield from self._arc_one_pass_steps(
                    radius, angle, distance, then, timeout_ms, stall_ms
                )
            )
        except MotionTimeout as error:
            self.stop_drive()
            config.protokolliere("ARC_SKIPPED", str(error))
            return False

    def _arc_one_pass_steps(self, radius, angle, distance, then, timeout_ms, stall_ms):
        """Fährt den Bogen einmal mit Gyro-Rückmeldung und gemeinsamem Profil.

        Gerechnet wird in Bogengrad: Bei einem Winkelziel misst der Gyro den
        Fortschritt, bei einem Streckenziel die Räder. Die andere Größe folgt
        über ``ARC_SHAPE_GAIN``, damit Strecke und Drehung zusammenpassen.
        """
        self.check_abort()
        self.drive_base.brake()
        target_value = angle if angle is not None else distance
        if radius == 0:
            # Radius 0 ist eine Drehung auf der Stelle.
            return (yield from self._turn_steps(angle, then, timeout_ms, False, True, stall_ms))
        self._telemetry_event("arc", 0, radius, target_value)

        r = abs(radius)
        forward = 1 if target_value > 0 else -1
        # Pybricks: positiver Radius dreht vorwärts im Uhrzeigersinn
        turn_sign = forward if radius > 0 else -forward
        mm_per_deg = r * STRAIGHT_DEG2RAD
        outer_mm_per_deg = (r + config.AXLE_TRACK_MM / 2) * STRAIGHT_DEG2RAD
        by_angle = angle is not None
        sweep = abs(angle) if by_angle else abs(distance) / mm_per_deg
        if sweep * outer_mm_per_deg <= config.ARC_ACCEPT_MM:
            self._telemetry_event("arc", 1, radius)
            return True

        settings = self.drive_base.settings()
        max_rate = min(
            config.ARC_MAX_RATE,
            config.ARC_MAX_OUTER_SPEED / outer_mm_per_deg,
            settings[0] / mm_per_deg,
        )
        min_rate = config.ARC_MIN_OUTER_SPEED / outer_mm_per_deg
        # Hochlaufen innerhalb der Grenzen der DriveBase, damit beide Achsen
        # gemeinsam beschleunigen und der Bogen schon am Anfang stimmt.
        accel = 0.9 * min(settings[3], settings[1] / mm_per_deg)
        decel = config.ARC_DECEL / outer_mm_per_deg
        # Bremsweg in Bogengrad: beim Winkelziel bremst die Drehung (wie turn),
        # beim Streckenziel die Vorwärtsfahrt.
        if by_angle:
            brake_decel = config.ARC_BRAKE_DECEL_DEG
            stop_offset = config.ARC_STOP_OFFSET_DEG
        else:
            brake_decel = config.ARC_BRAKE_DECEL_MM / mm_per_deg
            stop_offset = config.ARC_STOP_OFFSET_MM / mm_per_deg

        start_heading = self.drive_base.angle()
        start_distance = self.drive_base.distance()
        limit_ms = config.DRIVE_TIMEOUT_MS if timeout_ms is None else timeout_ms
        timer = StopWatch()
        last_ms = 0
        command_rate = 0
        last_progress = 0
        last_progress_ms = 0

        try:
            while True:
                self.check_abort()
                self._telemetry_tick()
                now = timer.time()
                state = self.drive_base.state()
                turned = (state[2] - start_heading) * turn_sign
                driven = (state[0] - start_distance) * forward / mm_per_deg
                if by_angle:
                    progress = turned
                    rate = max(0, state[3] * turn_sign)
                else:
                    progress = driven
                    rate = max(0, state[1] * forward / mm_per_deg)
                remaining = sweep - progress

                if max(turned, driven) - last_progress >= config.ARC_STALL_PROGRESS_DEG:
                    last_progress = max(turned, driven)
                    last_progress_ms = now

                # Reaktionsweg und Bremsweg aus der gemessenen Rate schätzen.
                stop_lead = (stop_offset
                             + rate * config.ARC_STOP_DELAY_MS / 1000
                             + rate * rate / (2 * brake_decel))
                if remaining <= stop_lead:
                    yield from self._drive_settle_steps(then)
                    state = self.drive_base.state()
                    final_turned = (state[2] - start_heading) * turn_sign
                    final_driven = (state[0] - start_distance) * forward / mm_per_deg
                    final = final_turned if by_angle else final_driven
                    config.protokolliere(
                        "ARC_DONE", "ms", timer.time(),
                        "sweep", sweep, "final", final, "error", sweep - final,
                        "shape_mm", (final_turned - final_driven) * mm_per_deg,
                        "stop_rate", rate, "brake_travel", final - progress,
                        "brake_lead", stop_lead,
                    )
                    self._telemetry_event("arc", 1, radius)
                    return True

                if now >= limit_ms:
                    raise MotionTimeout("arc timed out")
                if stall_ms and now - last_progress_ms >= stall_ms:
                    raise MotionTimeout("arc made no progress")

                approach = remaining - stop_lead
                profile_rate = (2 * decel * approach) ** 0.5
                command_rate = min(
                    max_rate,
                    command_rate + accel * (now - last_ms) / 1000,
                    max(min_rate, profile_rate),
                )
                last_ms = now
                # Drehung und Strecke ziehen sich gegenseitig auf den Kreis:
                # Wer vorauseilt, wird langsamer oder wartet, wer hängt, holt auf.
                middle = (turned + driven) / 2
                turn_rate = _sclamp(
                    command_rate + config.ARC_SHAPE_GAIN * (middle - turned),
                    0, 2 * command_rate,
                )
                speed = _sclamp(
                    command_rate + config.ARC_SHAPE_GAIN * (middle - driven),
                    0, 2 * command_rate,
                ) * mm_per_deg
                self.drive_base.drive(forward * speed, turn_sign * turn_rate)
                yield config.MOTION_POLL_MS
        except BaseException:
            self.drive_base.brake()
            self._telemetry_event("arc", 2, radius)
            raise

    def _drive_settle_steps(self, then):
        """Bremst und wartet, bis die Fahrbasis wirklich steht."""
        self.drive_base.brake()
        yield from self._pause_steps(config.ARC_SETTLE_MS)
        settle_timer = StopWatch()
        stable_since = None
        while True:
            self.check_abort()
            self._telemetry_tick()
            settle_now = settle_timer.time()
            state = self.drive_base.state()
            if (abs(state[3]) <= config.SMOOTH_TURN_STOP_RATE_DEG_S
                    and abs(state[1]) <= config.ARC_STOP_SPEED_MM_S):
                if stable_since is None:
                    stable_since = settle_now
                elif settle_now - stable_since >= config.SMOOTH_TURN_STOP_STABLE_MS:
                    break
            else:
                stable_since = None
            if settle_now >= config.SMOOTH_TURN_SETTLE_TIMEOUT_MS:
                raise MotionTimeout("arc did not settle after braking")
            yield config.MOTION_POLL_MS
        if then == Stop.COAST:
            self.drive_base.stop()

    def drive(self, speed, turn_rate=0):
        """Fährt kontinuierlich bis zum Programmabbruch.

        :param speed: Fahrgeschwindigkeit in Millimetern pro Sekunde.
        :param turn_rate: Drehrate in Grad pro Sekunde.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        self.check_abort()
        self._telemetry_event("drive", 0, speed, turn_rate)
        self.stop_drive()
        self.drive_base.drive(speed, turn_rate)

        try:
            while True:
                self.check_abort()
                self._telemetry_tick()
                wait(config.MOTION_POLL_MS)
        finally:
            self.stop_drive()
            self._telemetry_event("drive", 2, speed, turn_rate)

    # --- Anbaumotoren ---------------------------------------------------------
    # Alle Motorbewegungen haben zwei Grenzen:
    # timeout_ms: Höchstdauer der ganzen Bewegung.
    # stall_ms:   So lange darf sich der Motor nicht messbar drehen
    #             (MOTOR_STALL_PROGRESS_DEG), bevor die Bewegung als blockiert
    #             endet. 0 schaltet die Prüfung ab.
    # Endet eine Bewegung so, gibt die Methode False zurück und das Programm
    # läuft weiter.

    def _motor_travel_ms(self, motor, speed, travel):
        """Schätzt die Fahrzeit eines Motors für einen Weg.

        :param motor: Pybricks-Motor.
        :param speed: Gewünschte Geschwindigkeit in Grad pro Sekunde.
        :param travel: Weg in Grad.
        :return: Fahrzeit in Millisekunden.
        """
        try:
            speed_limit = motor.control.limits()[0]
        except (AttributeError, OSError, TypeError):
            speed_limit = abs(speed)
        speed = max(1, min(abs(speed), speed_limit))
        return abs(travel) * 1000 / speed

    def _motor_watch_steps(self, motor, done, speed, timeout_ms, stall_ms, min_progress):
        """Überwacht eine laufende Motorbewegung.

        :return: ``"done"``, ``"stalled"`` oder ``"timeout"``.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        # Bei sehr langsamen Motoren genügt die halbe erwartete Strecke.
        stall_progress = min(
            config.MOTOR_STALL_PROGRESS_DEG,
            abs(speed) * stall_ms / 2000,
        )
        try:
            return (
                yield from self._watch_steps(
                    done,
                    motor.angle,
                    timeout_ms,
                    min_progress,
                    stall_ms,
                    stall_progress,
                )
            )
        except BaseException:
            self.stop_attachment(motor)
            raise

    def motor_angle(
        self,
        motor,
        speed,
        angle,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Bewegt einen Motor um einen relativen Winkel.

        :param motor: Zu bewegender Pybricks-Motor.
        :param speed: Motorgeschwindigkeit in Grad pro Sekunde.
        :param angle: Relativer Motorwinkel in Grad.
        :param then: Motorverhalten nach Abschluss der Bewegung.
        :param timeout_ms: Maximale Dauer in Millisekunden. ``None`` nimmt die
            erwartete Fahrzeit plus 2 s, mindestens ``MOTOR_TIMEOUT_MS``.
        :param stall_ms: Zeit ohne Motordrehung bis zur Blockade. ``None``
            nimmt ``MOTOR_STALL_MS``, 0 schaltet die Prüfung ab.
        :return: ``True``, wenn der Motor am Ziel ist, sonst ``False``.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self._run(
            self._motor_angle_steps(motor, speed, angle, then, timeout_ms, stall_ms)
        )

    def _motor_angle_steps(self, motor, speed, angle, then, timeout_ms, stall_ms):
        """Schritte von ``motor_angle``."""
        self.check_abort()
        self._telemetry_event("motor_angle", 0, speed, angle)
        if angle == 0 or speed == 0:
            self._telemetry_event("motor_angle", 1, speed, angle)
            return True

        if timeout_ms is None:
            timeout_ms = max(
                config.MOTOR_TIMEOUT_MS,
                self._motor_travel_ms(motor, speed, angle) + 2000,
            )
        if stall_ms is None:
            stall_ms = config.MOTOR_STALL_MS

        # Pybricks: Das Vorzeichen der Geschwindigkeit dreht die Richtung um.
        target = motor.angle() + (angle if speed > 0 else -angle)
        motor.run_angle(speed, angle, then=then, wait=False)
        outcome = yield from self._motor_watch_steps(
            motor,
            motor.done,
            speed,
            timeout_ms,
            stall_ms,
            config.MOTION_MIN_PROGRESS_DEG,
        )

        if (
            outcome != "done"
            and abs(motor.angle() - target) > config.MOTOR_TARGET_TOLERANCE_DEG
        ):
            self.stop_attachment(motor)
            config.protokolliere("MOTOR_SKIPPED", "motor_angle", outcome,
                  "angle", motor.angle(), "target", target)
            self._telemetry_event("motor_angle", 2, speed, angle)
            return False

        # Am Ziel; ein noch feilender Regler hält von selbst.
        self._telemetry_event("motor_angle", 1, speed, angle)
        return True

    def motor_target(
        self,
        motor,
        speed,
        target,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Bewegt einen Motor auf einen absoluten Zielwinkel.

        Fertig, sobald der Motor ``MOTOR_TARGET_TOLERANCE_DEG`` am Ziel ist.

        :param motor: Zu bewegender Pybricks-Motor.
        :param speed: Maximale Motorgeschwindigkeit in Grad pro Sekunde.
        :param target: Absoluter Motorzielwinkel in Grad.
        :param then: Motorverhalten nach Abschluss der Bewegung.
        :param timeout_ms: Maximale Dauer in Millisekunden. ``None`` nimmt die
            erwartete Fahrzeit plus ``MOTOR_TARGET_TIMEOUT_MS``.
        :param stall_ms: Zeit ohne Motordrehung bis zur Blockade. ``None``
            nimmt ``MOTOR_STALL_MS``, 0 schaltet die Prüfung ab.
        :return: ``True``, wenn der Motor am Ziel ist, sonst ``False``.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self._run(
            self._motor_target_steps(motor, speed, target, then, timeout_ms, stall_ms)
        )

    def _motor_target_steps(self, motor, speed, target, then, timeout_ms, stall_ms):
        """Schritte von ``motor_target``."""
        self.check_abort()
        self._telemetry_event("motor_target", 0, speed, target)
        if timeout_ms is None:
            timeout_ms = (
                self._motor_travel_ms(motor, speed, target - motor.angle())
                + config.MOTOR_TARGET_TIMEOUT_MS
            )
        if stall_ms is None:
            stall_ms = config.MOTOR_STALL_MS

        motor.run_target(speed, target, then=then, wait=False)
        # Nicht auf motor.done() warten: Der Regler feilt noch Sekunden an
        # den letzten Graden. Nah genug am Ziel reicht.
        outcome = yield from self._motor_watch_steps(
            motor,
            lambda: abs(motor.angle() - target) <= config.MOTOR_TARGET_TOLERANCE_DEG,
            speed,
            timeout_ms,
            stall_ms,
            0,
        )
        if outcome != "done":
            config.protokolliere("MOTOR_SKIPPED", "motor_target", outcome,
                  "angle", motor.angle(), "target", target)

        if then == Stop.HOLD:
            motor.hold()
        elif then == Stop.BRAKE:
            motor.brake()
        else:
            motor.stop()
        self._telemetry_event("motor_target", 1 if outcome == "done" else 2, speed, target)
        return outcome == "done"

    def motor_time(
        self,
        motor,
        speed,
        time,
        then=Stop.HOLD,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Lässt einen Motor für eine festgelegte Dauer laufen.

        :param motor: Zu bewegender Pybricks-Motor.
        :param speed: Motorgeschwindigkeit in Grad pro Sekunde.
        :param time: Laufzeit in Millisekunden.
        :param then: Motorverhalten nach Abschluss der Bewegung.
        :param timeout_ms: Maximale Dauer in Millisekunden. ``None`` nimmt
            ``time`` plus 2 s, mindestens ``MOTOR_TIMEOUT_MS``.
        :param stall_ms: Zeit ohne Motordrehung bis zur Blockade. ``None`` oder
            0 schaltet die Prüfung ab, damit der Motor gegen einen Anschlag
            drücken darf.
        :return: ``True`` nach Ablauf der Laufzeit, sonst ``False``.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        return self._run(
            self._motor_time_steps(motor, speed, time, then, timeout_ms, stall_ms)
        )

    def _motor_time_steps(self, motor, speed, time, then, timeout_ms, stall_ms):
        """Schritte von ``motor_time``."""
        self.check_abort()
        self._telemetry_event("motor_time", 0, speed, time)
        if timeout_ms is None:
            timeout_ms = max(config.MOTOR_TIMEOUT_MS, time + 2000)
        if stall_ms is None:
            stall_ms = 0

        motor.run_time(speed, time, then=then, wait=False)
        outcome = yield from self._motor_watch_steps(
            motor,
            motor.done,
            speed,
            timeout_ms,
            stall_ms,
            config.MOTION_MIN_PROGRESS_DEG,
        )

        if outcome != "done":
            self.stop_attachment(motor)
            config.protokolliere("MOTOR_SKIPPED", "motor_time", outcome)
            self._telemetry_event("motor_time", 2, speed, time)
            return False

        self._telemetry_event("motor_time", 1, speed, time)
        return True

    def motor_until_stalled(
        self,
        motor,
        speed=300,
        then=Stop.COAST,
        timeout_ms=None,
        stall_ms=None,
    ):
        """Bewegt einen Motor bis zur Blockade oder zum Zeitlimit.

        :param motor: Zu bewegender Pybricks-Motor.
        :param speed: Motorgeschwindigkeit in Grad pro Sekunde.
        :param then: Motorverhalten nach erkannter Blockade.
        :param timeout_ms: Maximale Dauer in Millisekunden oder ``None``.
        :param stall_ms: Prüffenster: Dreht sich der Motor in dieser Zeit
            weniger als ``STALL_MIN_PROGRESS_DEG`` bzw.
            ``STALL_MIN_PROGRESS_RATIO`` der erwarteten Strecke, gilt er als
            blockiert. ``None`` nimmt ``STALL_PROGRESS_WINDOW_MS``.
        :return: Motorwinkel beim erkannten Stillstand oder ``None``, wenn das
            Zeitlimit ohne Blockade abläuft; das Programm läuft weiter.
        :raises ValueError: Wenn ``speed`` gleich null ist.
        :raises ProgramAborted: Wenn der Benutzer den Lauf abbricht.
        """
        if speed == 0:
            raise ValueError("motor_until_stalled needs a non-zero speed")
        return self._run(
            self._motor_until_stalled_steps(motor, speed, then, timeout_ms, stall_ms)
        )

    def _motor_until_stalled_steps(self, motor, speed, then, timeout_ms, stall_ms):
        """Schritte von ``motor_until_stalled``."""
        self.check_abort()
        self._telemetry_event("motor_until_stalled", 0, speed)
        self.stop_attachment(motor)

        timer = StopWatch()
        progress_window_started = timer.time()
        progress_window_angle = motor.angle()
        direction = 1 if speed > 0 else -1
        timeout_ms = config.STALL_TIMEOUT_MS if timeout_ms is None else timeout_ms
        window_ms = config.STALL_PROGRESS_WINDOW_MS if stall_ms is None else stall_ms
        expected_progress = abs(speed) * window_ms / 1000
        minimum_progress = max(
            config.STALL_MIN_PROGRESS_DEG,
            expected_progress * config.STALL_MIN_PROGRESS_RATIO,
        )
        stall_reason = ""

        motor.run(speed)

        try:
            while True:
                self.check_abort()
                self._telemetry_tick()
                now = timer.time()

                if motor.stalled():
                    stall_reason = "pybricks"
                    break

                if now - progress_window_started >= window_ms:
                    progress = (motor.angle() - progress_window_angle) * direction

                    if progress < minimum_progress:
                        stall_reason = "no_progress"
                        break

                    progress_window_started = now
                    progress_window_angle = motor.angle()

                if now >= timeout_ms:
                    self.stop_attachment(motor)
                    config.protokolliere("MOTOR_SKIPPED", "motor_until_stalled", "timeout")
                    self._telemetry_event("motor_until_stalled", 2, speed)
                    return None

                yield config.MOTION_POLL_MS
        except BaseException:
            self.stop_attachment(motor)
            raise

        if then == Stop.HOLD:
            motor.hold()
        elif then == Stop.BRAKE:
            motor.brake()
        else:
            motor.stop()

        config.protokolliere("MOTOR_STALLED", stall_reason, motor.angle())
        self._telemetry_event("motor_until_stalled", 1, speed, motor.angle())
        return motor.angle()


def _check_arc_target(angle, distance, radius=None):
    """Prüft, dass ein Kreisbogen einen Radius und genau ein Ziel hat.

    :raises ValueError: Wenn kein oder mehr als ein Ziel angegeben wurde
        oder der Radius 0 mit ``distance`` kommt.
    """
    if radius == 0 and distance is not None:
        raise ValueError("arc with radius 0 needs angle")
    if angle is None and distance is None:
        raise ValueError("arc needs angle or distance")
    if angle is not None and distance is not None:
        raise ValueError("arc accepts angle or distance, not both")
