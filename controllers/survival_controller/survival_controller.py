"""
survival_controller.py
======================
Behavioural Robotics - Practical Assessment
A "living" e-puck robot ("survivor") controlled by a SUBSUMPTION ARCHITECTURE.

Internal drives (0-100) rise over time:
    H = hunger, T = thirst, E = tiredness
Floor:  GREEN = food zone,  BLUE = water zone,  beige = normal ground.

10 behaviour layers, HIGHEST priority first.
The 5 compulsory behaviours form the LOWER layers (L1-L5) - a complete,
working survivor on their own. The 5 extra behaviours are ADDED ON TOP (L6-L10)
and only subsume the lower layers in their own situation:
    L10  B8   Emergency Wake-Up             (extra)  - inhibits Sleep
    L9   B10  Sleepy Wobble to Nest         (extra)
    L8   B9   Happy Dance & Exit            (extra)
    L7   B7   Go to Remembered Resource     (extra)
    L6   B6   Approach Target               (extra)
    ---------------------------------------------------------------
    L5   B2   Avoid Obstacles               (compulsory)
    L4   B5   Sleep                         (compulsory)
    L3   B3a  Eat   / B4a Drink             (compulsory)
    L2   B3   Search Food / B4 Search Water (compulsory)
    L1   B1   Wander                        (compulsory)

Every control step the layers are checked from the top. The first layer whose
trigger is true writes the motor command; every lower layer is SUPPRESSED.
A moving extra layer stands down (does not trigger) while an obstacle is ahead,
while the robot is eating/drinking or asleep, or while it is tired, so the
compulsory safety and survival layers underneath still get control.
"""

from controller import Supervisor
import math
import random

# =====================================================================
# PARAMETERS  (tune here)
# =====================================================================
MAX_SPEED = 6.28            # e-puck wheel limit (rad/s)
CRUISE = 4.0                # normal driving speed
TURN = 3.0                  # turning-on-the-spot speed

# --- drives ---
START_H, START_T, START_E = 20.0, 40.0, 10.0
RATE_H = 0.45               # hunger rise  per second
RATE_T = 0.50               # thirst rise  per second (faster than hunger)
RATE_E = 0.45               # tiredness rise per second (awake)
SLEEP_METABOLISM = 0.8      # hunger/thirst rise a bit slower while sleeping
RATE_CONSUME = 20.0         # how fast eating / drinking lowers H or T
RATE_REST = 0.5             # how fast sleeping lowers E
NEED = 60.0                 # H or T above this -> look for food / water
TIRED = 70.0                # E above this      -> go to nest and sleep
CRITICAL = 95.0             # H or T above this while asleep -> emergency wake-up

# --- sensors ---
OBSTACLE = 100.0            # front proximity value that means "something close"
SEE_FRACTION = 0.03         # fraction of front-camera floor pixels needed to "see" a zone

# --- places (minimal state, not a map) ---
NEST = (0.55, 0.55)         # sleeping spot in the empty top-right corner
NEST_RADIUS = 0.06

# --- timings (seconds) ---
AVOID_BACK, AVOID_FWD = 0.3, 0.4   # reverse, turn (grows if stuck in a corner), short push
ALARM_TIME = 1.5            # emergency wake-up "jolt"
DANCE_SPIN = 2.6            # about two full spins
SEARCH_RUN, SEARCH_SCAN = 3.5, 2.7   # scan = about one full turn

FOOD, WATER, GROUND = "FOOD", "WATER", "GROUND"

# =====================================================================
# DEVICES
# =====================================================================
robot = Supervisor()
TIME_STEP = int(robot.getBasicTimeStep())
DT = TIME_STEP / 1000.0

ps = []
for i in range(8):
    sensor = robot.getDevice(f"ps{i}")
    sensor.enable(TIME_STEP)
    ps.append(sensor)

front_cam = robot.getDevice("camera")
front_cam.enable(TIME_STEP)
ground_cam = robot.getDevice("ground_camera")
ground_cam.enable(TIME_STEP)
gps = robot.getDevice("gps")
gps.enable(TIME_STEP)
compass = robot.getDevice("compass")
compass.enable(TIME_STEP)

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for m in (left_motor, right_motor):
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

leds = [robot.getDevice(f"led{i}") for i in range(10)]   # led0-7 ring, led8 body, led9 front


# =====================================================================
# INTERNAL STATE  (drives + a few flags, like Brooks' AFSM registers)
# =====================================================================
class Mind:
    H, T, E = START_H, START_T, START_E
    sleeping = False
    sleep_inhibit = False       # set by Emergency Wake-Up (inhibition)
    consuming = None            # FOOD / WATER while eating / drinking
    entry_yaw = 0.0
    memory = {FOOD: None, WATER: None}
    avoid_t = 0.0
    avoid_total = 0.0
    avoid_dir = 1
    avoid_streak = 0
    avoid_end = -10.0
    alarm_t = 0.0
    dance_phase = None          # "spin" -> "turn" -> "exit"
    dance_t = 0.0
    dance_zone = None
    exit_yaw = 0.0
    off_zone_t = 0.0
    search_t = 0.0
    wander_t = 0.0
    wander_cmd = (CRUISE, CRUISE)
    seen_offset = 0.0
    approach_t = 0.0
    lost_t = 0.0
    # evaluation bookkeeping
    need_since = {FOOD: None, WATER: None}
    used_memory = {FOOD: False, WATER: False}
    searched = {FOOD: 0.0, WATER: 0.0}


mind = Mind()


# =====================================================================
# SENSING HELPERS
# =====================================================================
def classify(r, g, b):
    """Floor colour -> FOOD / WATER / GROUND (thresholds from the sensor test)."""
    if g - r > 25 and g - b > 15:
        return FOOD
    if b - r > 40 and b - g > 12:
        return WATER
    return GROUND


def ground_zone():
    img = ground_cam.getImage()
    if not img:
        return GROUND
    n = len(img) // 4                      # image bytes are B, G, R, A
    b = sum(img[0::4]) / n
    g = sum(img[1::4]) / n
    r = sum(img[2::4]) / n
    return classify(r, g, b)


def look_for(target):
    """Front camera: is the target colour on the floor ahead?
    Returns horizontal offset (-1 = far left, +1 = far right) or None.
    Only the LOWER half of the image is used, so the blue sky is ignored."""
    img = front_cam.getImage()
    if not img:
        return None
    w, h = front_cam.getWidth(), front_cam.getHeight()
    hits = total = 0
    x_sum = 0.0
    for y in range(h // 2 + 2, h, 2):
        row = y * w * 4
        for x in range(0, w, 2):
            i = row + x * 4
            total += 1
            if classify(img[i + 2], img[i + 1], img[i]) == target:
                hits += 1
                x_sum += x
    if total == 0 or hits < max(3, SEE_FRACTION * total):
        return None
    centre = (w - 1) / 2.0
    return (x_sum / hits - centre) / centre


def prox():
    return [s.getValue() for s in ps]


def front_max(v):
    return max(v[0], v[1], v[6], v[7])


def position():
    p = gps.getValues()
    return p[0], p[1]


def yaw():
    n = compass.getValues()
    return math.atan2(n[0], n[1])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v):
    return max(-MAX_SPEED, min(MAX_SPEED, v))


def steer_to(tx, ty, speed, wobble=0.0):
    """Turn towards a point using GPS + compass, then drive forward."""
    x, y = position()
    err = wrap(math.atan2(ty - y, tx - x) + wobble - yaw())
    if abs(err) > 0.7:
        s = TURN if err > 0 else -TURN
        return -s, s
    return speed * (1 - 1.2 * err), speed * (1 + 1.2 * err)


def turn_to(angle):
    err = wrap(angle - yaw())
    if abs(err) < 0.15:
        return None
    s = TURN if err > 0 else -TURN
    return -s, s


def at_nest():
    x, y = position()
    return math.hypot(x - NEST[0], y - NEST[1]) < NEST_RADIUS


def need():
    """Fixed priority: food is served before water when both are high,
    except that a CRITICAL drive (> 95) is always served first."""
    if max(mind.H, mind.T) > CRITICAL:
        return FOOD if mind.H >= mind.T else WATER
    if mind.H > NEED:
        return FOOD
    if mind.T > NEED:
        return WATER
    return None


def now():
    return robot.getTime()


def mmss(t=None):
    t = now() if t is None else t
    return f"{int(t // 60):02d}:{int(t % 60):02d}"


def log(msg):
    print(f"[{mmss()}] {msg}   (H={mind.H:.0f} T={mind.T:.0f} E={mind.E:.0f})")


# =====================================================================
# LED patterns (state display only - not a behaviour)
# =====================================================================
step_count = 0


def show_leds(beh):
    on = [0] * 10
    k = step_count
    if beh == "B2":                               # avoid
        on[9] = 1
    elif beh == "B8":                             # emergency wake-up
        on[0:8] = [1] * 8 if (k // 3) % 2 == 0 else [0] * 8
        on[9] = 1
    elif beh == "B5":                             # sleep
        on[8] = 1 if (k // 30) % 2 == 0 else 0
    elif beh == "B10":                            # sleepy wobble
        on[0:8] = [1] * 8 if (k // 20) % 2 == 0 else [0] * 8
    elif beh == "B3a/B4a":                        # eat / drink
        on[8] = 1
    elif beh == "B9":                             # happy dance
        on[(k // 2) % 8] = 1
        on[(k // 2 + 4) % 8] = 1
        on[8] = 1
    elif beh in ("B6", "B7"):                     # approach / memory
        on[0] = on[7] = 1
    elif beh == "B3/B4":                          # search
        on[(k // 5) % 8] = 1
    for i, led in enumerate(leds):
        if led is not None:
            led.set(on[i])


# =====================================================================
# THE 10 BEHAVIOUR LAYERS
# each layer = (trigger, action). action returns (left, right) wheel speeds
# =====================================================================

# ---- situation checks used by the extra (upper) layers -----------------
def obstacle_ahead(v):
    """True while a wall/object is in front or an avoid manoeuvre is running."""
    return front_max(v) > OBSTACLE or mind.avoid_t > 0


def survival_busy():
    """Robot is eating/drinking, asleep, or tired enough that rest comes first."""
    if mind.consuming or mind.sleeping:
        return True
    if mind.E > TIRED and not mind.sleep_inhibit:
        return True
    n = need()
    return n is not None and current_zone == n and (
        mind.memory[n] is not None or mind.searched[n] >= 1.0)   # standing on what it needs


# ---- L5  B2 Avoid Obstacles ---------------------------------------
def avoid_trigger(v):
    if mind.sleeping or mind.consuming:          # robot is standing still
        return False
    if front_max(v) > OBSTACLE and mind.avoid_t <= AVOID_FWD:
        if mind.avoid_t > 0 or now() - mind.avoid_end < 2.0:
            mind.avoid_streak += 1               # blocked again (corner): keep direction, turn more
        else:
            mind.avoid_streak = 0
            right_side = v[0] + v[1] + v[2]
            left_side = v[5] + v[6] + v[7]
            mind.avoid_dir = 1 if right_side > left_side else -1   # 1 = turn left
        turn_time = min(0.45 + 0.35 * mind.avoid_streak, 2.0)
        mind.avoid_total = AVOID_BACK + turn_time + AVOID_FWD
        mind.avoid_t = mind.avoid_total
    return mind.avoid_t > 0


def avoid_action(v):
    elapsed = mind.avoid_total - mind.avoid_t
    mind.avoid_t -= DT
    if mind.avoid_t <= 0:
        mind.avoid_end = now()
    if elapsed < AVOID_BACK:                     # 1) back off
        return -CRUISE, -CRUISE
    if mind.avoid_t > AVOID_FWD:                 # 2) turn away
        return -TURN * mind.avoid_dir, TURN * mind.avoid_dir
    return CRUISE, CRUISE                        # 3) short push forward


# ---- L10  B8 Emergency Wake-Up ----------------------------------------
def emergency_trigger(v):
    if mind.sleeping and max(mind.H, mind.T) > CRITICAL:
        mind.sleeping = False                    # INHIBIT the Sleep layer
        mind.sleep_inhibit = True
        mind.alarm_t = ALARM_TIME
        log("!!! EMERGENCY WAKE-UP - survival need is critical, sleep inhibited")
    return mind.alarm_t > 0


def emergency_action(v):
    mind.alarm_t -= DT
    s = MAX_SPEED if (step_count // 4) % 2 == 0 else -MAX_SPEED
    return -s, s                                 # startled wiggle


# ---- L4  B5 Sleep ----------------------------------------------------
def sleep_trigger(v):
    return mind.sleeping or (mind.E > TIRED and at_nest() and not mind.sleep_inhibit)


def sleep_action(v):
    if not mind.sleeping:
        mind.sleeping = True
        log("Zzz... fell asleep at the nest")
    mind.E -= RATE_REST * DT
    if mind.E <= 0:
        mind.E = 0.0
        mind.sleeping = False
        log("Woke up normally - fully rested")
    return 0.0, 0.0


# ---- L9  B10 Sleepy Wobble to Nest -----------------------------------
def wobble_trigger(v):
    if obstacle_ahead(v) or at_nest():           # let Avoid / Sleep (lower layers) act
        return False
    return mind.E > TIRED and not mind.sleeping and not mind.sleep_inhibit


def wobble_action(v):
    speed = CRUISE * (1 - mind.E / 100.0) + 2.0             # tiredness slows it down
    wobble = 0.45 * math.sin(2.5 * now())                   # zig-zag
    return steer_to(NEST[0], NEST[1], speed, wobble)


# ---- L3  B3a Eat / B4a Drink -----------------------------------------
current_zone = GROUND


def consume_trigger(v):
    z = current_zone
    if mind.consuming:                       # keep eating through brief colour flicker at the edge
        mind.lost_t = 0.0 if z == mind.consuming else mind.lost_t + DT
        return mind.lost_t < 0.5
    if z == GROUND or need() != z:
        return False
    # the very first time, the robot must actively forage (B3/B4) before it can eat / drink
    return mind.memory[z] is not None or mind.searched[z] >= 1.0


def consume_action(v):
    z = mind.consuming or current_zone
    if mind.consuming != z:
        mind.consuming = z
        mind.entry_yaw = yaw()
        how = "MEMORY" if mind.used_memory[z] else "SEARCH"
        if mind.need_since[z] is not None:
            log(f"Reached {z} after {now() - mind.need_since[z]:.1f} s (found by {how})")
        log("Eating..." if z == FOOD else "Drinking...")
    if z == FOOD:
        mind.H -= RATE_CONSUME * DT
        done = mind.H <= 0
    else:
        mind.T -= RATE_CONSUME * DT
        done = mind.T <= 0
    if done:
        if z == FOOD:
            mind.H = 0.0
        else:
            mind.T = 0.0
        x, y = position()
        a = yaw()
        mind.memory[z] = (x + 0.06 * math.cos(a), y + 0.06 * math.sin(a))
        mind.consuming = None
        mind.need_since[z] = None
        mind.used_memory[z] = False
        mind.searched[z] = 0.0
        mind.dance_phase, mind.dance_t, mind.dance_zone = "spin", DANCE_SPIN, z
        mind.exit_yaw = mind.entry_yaw + math.pi
        log(f"Satisfied! {z} location saved at ({mind.memory[z][0]:.2f}, {mind.memory[z][1]:.2f})")
    return 0.0, 0.0


# ---- L8  B9 Happy Dance & Exit ---------------------------------------
def dance_trigger(v):
    return mind.dance_phase is not None and not obstacle_ahead(v)


def dance_action(v):
    if mind.dance_phase == "spin":
        mind.dance_t -= DT
        if mind.dance_t <= 0:
            mind.dance_phase = "turn"
        return MAX_SPEED, -MAX_SPEED
    if mind.dance_phase == "turn":
        cmd = turn_to(mind.exit_yaw)
        if cmd is None:
            mind.dance_phase, mind.dance_t, mind.off_zone_t = "exit", 8.0, 0.0
            return CRUISE, CRUISE
        return cmd
    # exit: drive out until clearly off the zone
    mind.dance_t -= DT
    mind.off_zone_t = mind.off_zone_t + DT if current_zone != mind.dance_zone else 0.0
    if mind.off_zone_t > 0.6 or mind.dance_t <= 0:
        mind.dance_phase = None
        log("Left the zone - back to normal life")
    return CRUISE, CRUISE


# ---- L6  B6 Approach Target ------------------------------------------
def approach_trigger(v):
    n = need()
    if n is None or obstacle_ahead(v) or survival_busy():
        return False
    if mind.memory[n] is None and mind.searched[n] < 1.0:
        return False                             # first time: start searching, then home in
    off = look_for(n)
    if off is not None:
        mind.seen_offset = off
        mind.approach_t = 0.8                    # keep going briefly if it flickers out of view
        return True
    mind.approach_t -= DT
    mind.seen_offset *= 0.9
    return mind.approach_t > 0


def approach_action(v):
    off = mind.seen_offset
    return clamp(CRUISE * (1 + 0.8 * off)), clamp(CRUISE * (1 - 0.8 * off))


# ---- L7  B7 Go to Remembered Resource --------------------------------
def memory_trigger(v):
    n = need()
    if n is None or mind.memory[n] is None:
        return False
    if obstacle_ahead(v) or survival_busy():
        return False
    return look_for(n) is None and mind.approach_t <= 0   # target in view -> Approach (L6) homes in


def memory_action(v):
    n = need()
    mind.used_memory[n] = True
    tx, ty = mind.memory[n]
    x, y = position()
    if math.hypot(tx - x, ty - y) < 0.03:        # arrived but nothing here -> forget
        mind.memory[n] = None
        log(f"Memory of {n} was wrong - forgetting it")
        return 0.0, 0.0
    return steer_to(tx, ty, CRUISE)


# ---- L2  B3 / B4 Search Food / Water ---------------------------------
def search_trigger(v):
    return need() is not None


def search_action(v):
    if mind.searched[need()] == 0.0:
        mind.search_t = SEARCH_RUN               # start by looking around
    mind.searched[need()] += DT
    mind.search_t = (mind.search_t + DT) % (SEARCH_RUN + SEARCH_SCAN)
    if mind.search_t < SEARCH_RUN:
        return CRUISE + 1.0, CRUISE + 1.0       # purposeful straight run
    return -TURN, TURN                           # look around (scan)


# ---- L1  B1 Wander ---------------------------------------------------
def wander_trigger(v):
    return True


def wander_action(v):
    mind.wander_t -= DT
    if mind.wander_t <= 0:
        mind.wander_t = random.uniform(1.5, 3.5)
        curve = random.uniform(-1.2, 1.2)
        base = CRUISE * 0.75
        mind.wander_cmd = (base - curve, base + curve)
    return mind.wander_cmd


LAYERS = [  # (layer, behaviour, name, trigger, action, label colour)
    # ---- extra behaviours (added on top) ----
    ("L10", "B8", "EMERGENCY WAKE-UP", emergency_trigger, emergency_action, 0xFF2020),
    ("L9", "B10", "SLEEPY WOBBLE TO NEST", wobble_trigger, wobble_action, 0xB59CFF),
    ("L8", "B9", "HAPPY DANCE & EXIT", dance_trigger, dance_action, 0xFFD000),
    ("L7", "B7", "GO TO REMEMBERED RESOURCE", memory_trigger, memory_action, 0x40D0FF),
    ("L6", "B6", "APPROACH TARGET", approach_trigger, approach_action, 0x40D0FF),
    # ---- compulsory behaviours (lower layers) ----
    ("L5", "B2", "AVOID OBSTACLES", avoid_trigger, avoid_action, 0xFF4040),
    ("L4", "B5", "SLEEP", sleep_trigger, sleep_action, 0xB59CFF),
    ("L3", "B3a/B4a", "EAT / DRINK", consume_trigger, consume_action, 0x40FF70),
    ("L2", "B3/B4", "SEARCH", search_trigger, search_action, 0x40D0FF),
    ("L1", "B1", "WANDER", wander_trigger, wander_action, 0xFFFFFF),
]

CHECKLIST = ["WANDER", "AVOID", "SEARCH FOOD", "EAT", "SEARCH WATER", "DRINK", "SLEEP",
             "APPROACH", "MEMORY", "EMERGENCY", "DANCE", "WOBBLE"]
shown = set()


def checklist_key(beh):
    n = need()
    return {
        "B2": "AVOID", "B8": "EMERGENCY", "B5": "SLEEP", "B10": "WOBBLE",
        "B3a/B4a": "EAT" if (mind.consuming or current_zone) == FOOD else "DRINK",
        "B9": "DANCE", "B6": "APPROACH", "B7": "MEMORY",
        "B3/B4": "SEARCH FOOD" if n == FOOD else "SEARCH WATER", "B1": "WANDER",
    }[beh]


def bar(value):
    filled = int(round(value / 10))
    return "[" + "#" * filled + "-" * (10 - filled) + f"] {value:3.0f}"


def show_label(layer, beh, name, colour):
    detail = ""
    n = need()
    if beh in ("B3/B4", "B7", "B6") and n:
        detail = f" ({n.lower()})"
    if beh == "B3a/B4a":
        detail = " (eating)" if (mind.consuming or current_zone) == FOOD else " (drinking)"
    font = "Lucida Console"
    robot.setLabel(0, f"{layer} {beh}: {name}{detail}", 0.01, 0.01, 0.075, colour, 0, "Arial")
    robot.setLabel(1, f"Hunger    {bar(mind.H)}", 0.01, 0.07, 0.06, 0xFFFFFF, 0, font)
    robot.setLabel(2, f"Thirst    {bar(mind.T)}", 0.01, 0.11, 0.06, 0xFFFFFF, 0, font)
    robot.setLabel(3, f"Tiredness {bar(mind.E)}", 0.01, 0.15, 0.06, 0xFFFFFF, 0, font)
    robot.setLabel(4, f"time {mmss()}   behaviours shown {count_shown()}/10", 0.01, 0.19, 0.05,
                   0xFFFFFF, 0, font)


def count_shown():
    groups = [{"WANDER"}, {"AVOID"}, {"SEARCH FOOD", "EAT"}, {"SEARCH WATER", "DRINK"},
              {"SLEEP"}, {"APPROACH"}, {"MEMORY"}, {"EMERGENCY"}, {"DANCE"}, {"WOBBLE"}]
    return sum(1 for g in groups if g <= shown)


# =====================================================================
# MAIN LOOP
# =====================================================================
try:
    log_file = open("behaviour_log.csv", "w")
    log_file.write("time,layer,behaviour,hunger,thirst,tiredness,x,y\n")
except OSError:
    log_file = None

active = None
all_done = False
print("=== Survivor robot started - subsumption controller with 10 layers ===")

while robot.step(TIME_STEP) != -1:
    step_count += 1

    # 1) drives change over time
    metab = SLEEP_METABOLISM if mind.sleeping else 1.0
    mind.H = min(100.0, mind.H + RATE_H * DT * metab)
    mind.T = min(100.0, mind.T + RATE_T * DT * metab)
    if not mind.sleeping:
        mind.E = min(100.0, mind.E + RATE_E * DT)
    for z in (FOOD, WATER):
        if need() == z and mind.need_since[z] is None:
            mind.need_since[z] = now()

    # 2) sense
    v = prox()
    current_zone = ground_zone()

    # 3) arbitration: top-down, first triggered layer wins, lower ones suppressed
    for layer, beh, name, trigger, action, colour in LAYERS:
        if trigger(v):
            left, right = action(v)
            break

    if beh != "B3a/B4a":
        mind.consuming = None
    if beh in ("B8", "B5", "B10"):               # emergency / sleep / tiredness cancels a pending dance
        mind.dance_phase = None
    if mind.sleep_inhibit and max(mind.H, mind.T) < NEED and mind.consuming is None:
        mind.sleep_inhibit = False               # inhibition released once survival needs are met
        log("Survival needs met - sleep allowed again")

    # 4) act
    left_motor.setVelocity(clamp(left))
    right_motor.setVelocity(clamp(right))
    show_leds(beh)
    show_label(layer, beh, name, colour)

    # 5) evidence for the report: transitions, checklist, CSV log
    key = checklist_key(beh)
    if key not in shown:
        shown.add(key)
    if layer != active:
        detail = f" [{key}]" if key != name else ""
        log(f"{active or 'START'} -> {layer} {beh} {name}{detail}")
        active = layer
    if not all_done and count_shown() == 10:
        all_done = True
        log("*** ALL 10 BEHAVIOURS HAVE BEEN SHOWN ***")
    if log_file and step_count % max(1, int(0.5 / DT)) == 0:
        x, y = position()
        log_file.write(f"{now():.1f},{layer},{key},{mind.H:.1f},{mind.T:.1f},{mind.E:.1f},{x:.3f},{y:.3f}\n")
        log_file.flush()