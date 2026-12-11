from pybricks.parameters import Direction, Port

LEFT_ATTACHMENT_PORT = Port.A
RIGHT_ATTACHMENT_PORT = Port.B
LEFT_DRIVE_PORT = Port.C
RIGHT_DRIVE_PORT = Port.D
FORCE_SENSOR_PORT = Port.F

LEFT_DRIVE_DIRECTION = Direction.COUNTERCLOCKWISE
RIGHT_DRIVE_DIRECTION = Direction.CLOCKWISE

WHEEL_DIAMETER_MM = 62.4
AXLE_TRACK_MM = 80

DEFAULT_STRAIGHT_SPEED = 450
DEFAULT_STRAIGHT_ACCELERATION = 700
DEFAULT_TURN_RATE = 100
DEFAULT_TURN_ACCELERATION = 300

DEFAULT_DRIVEBASE_SETTINGS = (
    DEFAULT_STRAIGHT_SPEED,
    DEFAULT_STRAIGHT_ACCELERATION,
    DEFAULT_TURN_RATE,
    DEFAULT_TURN_ACCELERATION,
)


MOTION_POLL_MS = 10
MOTION_START_GUARD_MS = 30
MOTION_MIN_PROGRESS_DEG = 0.5
MOTION_MIN_PROGRESS_MM = 2
DRIVE_TIMEOUT_MS = 20000
MOTOR_TIMEOUT_MS = 10000
MOTOR_TARGET_TOLERANCE_DEG = 6
# motor_target: Zeitreserve zusätzlich zur erwarteten Fahrzeit.
MOTOR_TARGET_TIMEOUT_MS = 1000

# Blockade-Erkennung (stall_ms in den Methoden überschreibt den Standard):
# Dreht sich ein Anbaumotor so lange nicht um MOTOR_STALL_PROGRESS_DEG, endet
# die Bewegung mit False und das Programm läuft weiter. Gilt für motor_angle
# und motor_target; bei motor_time ist sie nur mit stall_ms aktiv.
MOTOR_STALL_MS = 300
MOTOR_STALL_PROGRESS_DEG = 2
# Dasselbe für arc, gemessen am äußeren Rad (Radgrad).
DRIVE_STALL_MS = 600
DRIVE_STALL_PROGRESS_DEG = 3

STRAIGHT_BRAKE_REACTION_MS = 20
STRAIGHT_MIN_BRAKE_LEAD_MM = 3
STRAIGHT_BRAKE_SETTLE_MS = 50
STRAIGHT_COMPLETION_TOLERANCE_MM = 15

TURN_POSITION_TOLERANCE_DEG = 1
TURN_BRAKE_LEAD_DEG = 1.7
TURN_COMPLETION_TOLERANCE_DEG = 2
TURN_CORRECTION_ATTEMPTS = 2
TURN_CORRECTION_TIMEOUT_MS = 4000

TURN_COMPENSATION_DEG = 6
TURN_BRAKE_SETTLE_MS = 120
TURN_LOG_INTERVAL_MS = 250

# Ein-Pass-Drehung; Startwerte auf der Wettkampfmatte prüfen.
SMOOTH_TURN_MAX_RATE = 160       # Grad pro Sekunde
SMOOTH_TURN_SHORT_LIMIT_DEG = 60
SMOOTH_TURN_SHORT_MAX_RATE = 90
SMOOTH_TURN_MIN_RATE = 28        # kleinste zuverlässige Dauerdrehung
SMOOTH_TURN_DECEL = 450         # Grad pro Sekunde zum Abbremsen
SMOOTH_TURN_STOP_DELAY_MS = 20  # Reaktionszeit und passives Bremsen
SMOOTH_TURN_STOP_OFFSET_DEG = 0.35
SMOOTH_TURN_BRAKE_DECEL = 2100  # bestes Profil aus 36 Hub-Messungen
SMOOTH_TURN_SETTLE_MS = 90
SMOOTH_TURN_SETTLE_TIMEOUT_MS = 400
SMOOTH_TURN_STOP_RATE_DEG_S = 5
SMOOTH_TURN_STOP_STABLE_MS = 30
SMOOTH_TURN_ACCEPT_DEG = 1.0
SMOOTH_TURN_STALL_MS = 600       # Zeit ohne messbaren Drehfortschritt
SMOOTH_TURN_STALL_PROGRESS_DEG = 0.5
SMOOTH_TURN_DEBUG = True

# motor_until_stalled: STALL_PROGRESS_WINDOW_MS ist der Standard für stall_ms.
STALL_TIMEOUT_MS = 6000
STALL_PROGRESS_WINDOW_MS = 700
STALL_MIN_PROGRESS_DEG = 3
STALL_MIN_PROGRESS_RATIO = 0.10

# False: keine Konsolenausgaben. Telemetrie ist kein Schalter mehr, sondern
# wird im Programm mit robot.start_telemetry() / robot.send_telemetry() gesteuert.
CONSOLE_OUTPUT = True

TELEMETRY_SAMPLE_MS = 20
# Fester Speicher, einmal beim ersten start_telemetry() reserviert. Ist er voll,
# wird jeder zweite Messpunkt verworfen und der Abstand verdoppelt -- lange
# Aufnahmen über mehrere Programme werden gröber, brechen aber nicht ab.
# Senden kostet etwa 1 Sekunde je 3 KB.
TELEMETRY_BUFFER_BYTES = 80000


def protokolliere(*werte, **optionen):
    if CONSOLE_OUTPUT:
        print(*werte, **optionen)

# Kreisbogen (arc) in einem Zug, gerechnet am äußeren Rad. Startwerte aus der
# Simulation mit den Drohnenfiech-Runs; auf der Matte nachprüfen (ARC_DONE).
ARC_MAX_RATE = 160               # Grad pro Sekunde Richtungsänderung
ARC_MAX_OUTER_SPEED = 420        # mm/s am äußeren Rad
ARC_MIN_OUTER_SPEED = 25         # mm/s, langsamste zuverlässige Fahrt am Ende
ARC_DECEL = 1000                 # mm/s² am äußeren Rad zum Abbremsen
ARC_BRAKE_DECEL_DEG = 2100      # Grad/s², passives Bremsen der Drehung (Winkelziel)
ARC_BRAKE_DECEL_MM = 1500        # mm/s², passives Bremsen der Fahrt (Streckenziel)
ARC_STOP_DELAY_MS = 20
ARC_STOP_OFFSET_DEG = 0.35
ARC_STOP_OFFSET_MM = 0.5
ARC_SHAPE_GAIN = 8.0             # 1/s: Drehung und Strecke halten sich gegenseitig auf dem Kreis
ARC_ACCEPT_MM = 0.5
ARC_STALL_PROGRESS_DEG = 0.5
ARC_STOP_SPEED_MM_S = 10
ARC_SETTLE_MS = 90
