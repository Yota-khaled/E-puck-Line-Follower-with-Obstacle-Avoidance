from controller import Robot, DistanceSensor, Motor, Camera

# ================================================================
#  CONSTANTS
# ================================================================
TIME_STEP = 32
NB_DIST_SENS = 8

PS_RIGHT_00   = 0   # front-right
PS_RIGHT_45   = 1   # near-right
PS_RIGHT_90   = 2   # side-right
PS_RIGHT_REAR = 3
PS_LEFT_REAR  = 4
PS_LEFT_90    = 5   # side-left
PS_LEFT_45    = 6   # near-left
PS_LEFT_00    = 7   # front-left

NB_GROUND_SENS = 3
GS_LEFT   = 0
GS_CENTER = 1
GS_RIGHT  = 2

PS_OFFSET_SIMULATION = [300] * 8

# ── Track A thresholds (on-line obstacle avoidance) ───────────
PS_A = 300   # obstacle detected ahead
PS_B = 100   # near-side sensor clear check
PS_C = 80    # side clear threshold for ending recovery

# ── Wall/obstacle detection threshold for SEARCH mode ─────────
SEARCH_OBSTACLE_THRESHOLD = 150

# ── Ground sensor line threshold ──────────────────────────────
GS_LINE_THRESHOLD = 400

# ── Search sweep settings ─────────────────────────────────────
SEARCH_ARC_STEPS     = 60
SEARCH_REVERSE_STEPS = 10
SEARCH_FAST = 250
SEARCH_SLOW =  30

# ── Search dodge settings ─────────────────────────────────────
DODGE_TURN_STEPS    = 20
DODGE_FORWARD_STEPS = 25

# ── Avoidance sub-phases ──────────────────────────────────────

# ================================================================
#  ROBOT SETUP
# ================================================================
robot = Robot()

# ── Proximity(Distance) sensors ─────────────────────────────────────────
ps = []
for i in range(NB_DIST_SENS):
    s = robot.getDevice(f'ps{i}')
    s.enable(TIME_STEP)
    ps.append(s)

# ── Ground sensors ────────────────────────────────────────────
gs = []
for i in range(NB_GROUND_SENS):
    s = robot.getDevice(f'gs{i}')
    s.enable(TIME_STEP)
    gs.append(s)

# ── Motors ────────────────────────────────────────────────────
left_motor  = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# ── Camera ────────────────────────────────────────────────────
# The E-puck camera is named 'camera' in Webots.
# Enabling it makes the live feed appear in the top-left of the
# Webots window automatically. No extra code is needed beyond this.
camera = robot.getDevice('camera')
camera.enable(TIME_STEP)
# Optional: if you want to know the image dimensions at startup:
cam_width  = camera.getWidth()   # typically 160 pixels for E-puck
cam_height = camera.getHeight()  # typically 120 pixels for E-puck

# ================================================================
#  STATE FLAGS
# ================================================================
ontrack  = True   # Robot is on the line and following it normally
avoiding = False  # Obstacle detected, robot is pivoting away from it
around   = False  # Robot is traveling alongside the obstacle
recovery = False  # Robot re-found the line, re-centering on it

avoid_dir = 1   # +1 = obstacle on LEFT  → steer RIGHT (go around right side)
                # -1 = obstacle on RIGHT → steer LEFT  (go around left side)

searching      = False  # Line is completely lost, robot is sweeping to find it
search_dodging = False  # Obstacle hit WHILE searching, doing a mini-dodge
dodge_phase    = 0

last_turn_dir  = 1
lost_counter   = 0
LOST_LIMIT     = 50

search_step    = 0
search_arc_dir = 1
dodge_step     = 0

just_found_counter  = 0
JUST_FOUND_DURATION = 30

# ================================================================
#  HELPERS
# ================================================================

def set_motors(l, r):
    SCALE = 0.00628
    MAX   = 6.28
    left_motor.setVelocity (max(-MAX, min(MAX, l * SCALE)))
    right_motor.setVelocity(max(-MAX, min(MAX, r * SCALE)))


def line_visible(gs_vals):
    return any(v < GS_LINE_THRESHOLD for v in gs_vals)


def any_obstacle_near(ps_vals, threshold):
    check_sensors = [0, 1, 2, 5, 6, 7]
    return any(ps_vals[i] > threshold for i in check_sensors)


def front_blocked(ps_vals, threshold):
    return (ps_vals[PS_LEFT_00]  > threshold or
            ps_vals[PS_RIGHT_00] > threshold or
            ps_vals[PS_LEFT_45]  > threshold or
            ps_vals[PS_RIGHT_45] > threshold)


def choose_avoid_dir(ps_vals):
    """
    Decide which side to go around the obstacle.
    Compare the total proximity on the left vs right front sensors.
    Go around the side that has LESS obstruction (more open space).
    Returns +1  → obstacle is more on the LEFT  → steer RIGHT (go around right)
    Returns -1  → obstacle is more on the RIGHT → steer LEFT  (go around left)
    """
    right_pressure = ps_vals[PS_RIGHT_00] + ps_vals[PS_RIGHT_45] + ps_vals[PS_RIGHT_90]
    left_pressure  = ps_vals[PS_LEFT_00]  + ps_vals[PS_LEFT_45]  + ps_vals[PS_LEFT_90]
    if right_pressure >= left_pressure:
        return -1   # obstacle heavier on right → turn LEFT to go around left side
    else:
        return 1    # obstacle heavier on left  → turn RIGHT to go around right side


def dodge_direction(ps_vals):
    right_side = ps_vals[PS_RIGHT_00] + ps_vals[PS_RIGHT_45] + ps_vals[PS_RIGHT_90]
    left_side  = ps_vals[PS_LEFT_00]  + ps_vals[PS_LEFT_45]  + ps_vals[PS_LEFT_90]
    return -1 if right_side >= left_side else 1


# ================================================================
#  MAIN LOOP
# ================================================================
while robot.step(TIME_STEP) != -1:

    # ── Read sensors ──────────────────────────────────────────
    ps_value = [max(0, int(ps[i].getValue() - PS_OFFSET_SIMULATION[i]))
                for i in range(NB_DIST_SENS)]
    gs_value = [gs[i].getValue() for i in range(NB_GROUND_SENS)]

    # ── Read camera (required every step to keep the feed alive) ──
    # camera.getImage() returns the raw pixel bytes. Calling it each
    # step is what keeps the live view updating in the Webots window.
    # You don't have to do anything with the data — just calling it
    # is enough to keep the feed visible.
    image = camera.getImage()

    on_black = line_visible(gs_value)
    track_a_avoidance_active = avoiding or around or recovery

    print(f"GS {gs_value[0]:4.0f}/{gs_value[1]:4.0f}/{gs_value[2]:4.0f} "
          f"on={on_black} | "
          f"PS fl={ps_value[PS_LEFT_00]:4d} fr={ps_value[PS_RIGHT_00]:4d} "
          f"sl={ps_value[PS_LEFT_90]:4d} sr={ps_value[PS_RIGHT_90]:4d} "
          f"nl={ps_value[PS_LEFT_45]:4d} nr={ps_value[PS_RIGHT_45]:4d}")
    print(f"  [A] ontrack={ontrack} avoid={avoiding} dir={avoid_dir} "
          f"around={around} recov={recovery} | "
          f"[B] search={searching} dodge={search_dodging} ph={dodge_phase} | "
          f"just_found={just_found_counter>0}")

    speed_left  = 0
    speed_right = 0

    # ================================================================
    #  LINE FOUND DURING SEARCH – RESET AND FOLLOW IMMEDIATELY
    # ================================================================
    if on_black and searching:
        print("  *** LINE FOUND → BACK ON TRACK (IMMEDIATE FOLLOW) ***")
        searching      = False
        search_dodging = False
        search_step    = 0
        dodge_step     = 0
        dodge_phase    = 0
        ontrack        = True
        lost_counter   = 0
        avoiding = False
        around   = False
        recovery = False
        just_found_counter = JUST_FOUND_DURATION

    # ================================================================
    #  TRACK TRANSITION: A → B (line genuinely lost)
    # ================================================================
    if ontrack and not on_black:
        if not track_a_avoidance_active:
            lost_counter += 1
            if lost_counter >= LOST_LIMIT:
                print("  *** LINE LOST → SEARCHING ***")
                ontrack        = False
                searching      = True
                search_step    = 0
                search_arc_dir = last_turn_dir
                lost_counter   = 0
                avoiding = False
                around   = False
                recovery = False
        else:
            lost_counter = 0
    else:
        lost_counter = 0

    # ================================================================
    #  TRACK A  -  ON-LINE BEHAVIOUR (robust, high-gain follower)
    # ================================================================
    if ontrack:
        delta_s = gs_value[GS_RIGHT] - gs_value[GS_LEFT]

        if just_found_counter > 0:
            base_speed = 180
            kp         = 3.5
            max_turn   = 350
            just_found_counter -= 1
        else:
            base_speed = 160
            kp         = 2.0
            max_turn   = 300

        turn = kp * delta_s
        turn = max(-max_turn, min(max_turn, turn))

        speed_left  = base_speed - turn
        speed_right = base_speed + turn
        speed_left  = max(-300, min(300, speed_left))
        speed_right = max(-300, min(300, speed_right))

        if delta_s > 10:
            last_turn_dir = 1
        elif delta_s < -10:
            last_turn_dir = -1

    # ================================================================
    #  OBSTACLE AVOIDANCE  (Track A – on line)
    # ================================================================
    if not searching:

        # ── Phase 1: AVOID – obstacle detected ahead ──────────────
        if not avoiding and not around and not recovery:
            if ps_value[PS_LEFT_00] > PS_A or ps_value[PS_RIGHT_00] > PS_A:
                avoid_dir = choose_avoid_dir(ps_value)
                avoiding  = True
                ontrack   = False
                print(f"  *** OBSTACLE AHEAD → AVOID dir={avoid_dir} ***")

        if avoiding:
            if avoid_dir == -1:
                speed_left  = -200
                speed_right =  200
                side_sensor     = ps_value[PS_RIGHT_90]
                forward_clear   = (ps_value[PS_LEFT_00]  <= PS_B and
                                   ps_value[PS_LEFT_45]  <= PS_B and
                                   ps_value[PS_RIGHT_00] <= PS_B and
                                   ps_value[PS_RIGHT_45] <= PS_B)
                obstacle_on_side = side_sensor >= PS_A
                if forward_clear and not obstacle_on_side:
                    avoiding = False
                    around   = True
                    print("  *** AVOID → AROUND (left turn complete) ***")
            else:
                speed_left  =  200
                speed_right = -200
                side_sensor     = ps_value[PS_LEFT_90]
                forward_clear   = (ps_value[PS_LEFT_00]  <= PS_B and
                                   ps_value[PS_LEFT_45]  <= PS_B and
                                   ps_value[PS_RIGHT_00] <= PS_B and
                                   ps_value[PS_RIGHT_45] <= PS_B)
                obstacle_on_side = side_sensor >= PS_A
                if forward_clear and not obstacle_on_side:
                    avoiding = False
                    around   = True
                    print("  *** AVOID → AROUND (right turn complete) ***")

        # ── Phase 2: AROUND – travel alongside the obstacle ───────
        if around:
            if avoid_dir == -1:
                # Obstacle was on the RIGHT → robot turned LEFT → now hugging right side
                # Monitor RIGHT sensors to stay close but not crash
                right_side_clear = ps_value[PS_RIGHT_90] < (PS_A - 20)   # = 280
                right_near_clear = ps_value[PS_RIGHT_45] < PS_B           # = 100
                if right_side_clear and right_near_clear:
                    # Gap opening on the right → curve right to keep hugging obstacle
                    speed_left  =  200
                    speed_right = -100
                else:
                    # Obstacle still close on right → drive forward alongside it
                    speed_left  = 200
                    speed_right = 150
            else:
                # avoid_dir == +1
                # Obstacle was on the LEFT → robot turned RIGHT → now hugging left side
                # Monitor LEFT sensors to stay close but not crash
                left_side_clear = ps_value[PS_LEFT_90] < (PS_A - 20)    # = 280
                left_near_clear = ps_value[PS_LEFT_45] < PS_B            # = 100
                if left_side_clear and left_near_clear:
                    # Gap opening on the left → curve left to keep hugging obstacle
                    speed_left  = -100
                    speed_right =  200
                else:
                    # Obstacle still close on left → drive forward alongside it
                    speed_left  = 150
                    speed_right = 200
 
            if on_black:
                around   = False
                recovery = True
                print("  *** AROUND → RECOVERY (line detected) ***")

        # ── Phase 3: RECOVERY – re-centre on the line ─────────────
        if recovery:
            if on_black:
                delta_s = gs_value[GS_RIGHT] - gs_value[GS_LEFT]
                base_speed = 150
                kp_rec = 1.5
                speed_left  = base_speed - kp_rec * delta_s
                speed_right = base_speed + kp_rec * delta_s
                side_clear = (ps_value[PS_LEFT_90]  <= PS_C and
                              ps_value[PS_RIGHT_90] <= PS_C)
                if abs(delta_s) < 30 and side_clear:
                    recovery  = False
                    ontrack   = True
                    print("  *** RECOVERY DONE → BACK ON TRACK ***")
            else:
                if avoid_dir == -1:
                    speed_left  = -80
                    speed_right =  120
                else:
                    speed_left  =  120
                    speed_right = -80

    # ================================================================
    #  TRACK B  -  SEARCH BEHAVIOUR
    # ================================================================
    if searching:
        obstacle_detected = any_obstacle_near(ps_value, SEARCH_OBSTACLE_THRESHOLD)

        if obstacle_detected and not search_dodging:
            search_dodging = True
            dodge_step     = 0
            dodge_phase    = 0
            last_turn_dir  = dodge_direction(ps_value)
            print(f"  *** OBSTACLE/WALL → DODGE dir={last_turn_dir} ***")

        if search_dodging:
            dodge_step += 1

            if dodge_phase == 0:
                if dodge_step <= DODGE_TURN_STEPS:
                    if last_turn_dir < 0:
                        speed_left  = -180
                        speed_right =  220
                    else:
                        speed_left  =  220
                        speed_right = -180
                else:
                    dodge_phase = 1
                    dodge_step  = 0

            elif dodge_phase == 1:
                if dodge_step <= DODGE_FORWARD_STEPS:
                    if any_obstacle_near(ps_value, SEARCH_OBSTACLE_THRESHOLD):
                        if last_turn_dir < 0:
                            speed_left  = -150
                            speed_right =  200
                        else:
                            speed_left  =  200
                            speed_right = -150
                    else:
                        speed_left  = 180
                        speed_right = 180
                else:
                    search_dodging = False
                    dodge_step     = 0
                    dodge_phase    = 0
                    search_arc_dir *= -1
                    search_step    = 0
                    avoiding = False
                    around   = False
                    recovery = False
                    print("  *** DODGE DONE → RESUME SEARCH ***")

        if not search_dodging:
            search_step += 1
            arc_cycle = SEARCH_ARC_STEPS + SEARCH_REVERSE_STEPS
            arc_phase = search_step % arc_cycle

            if arc_phase < SEARCH_REVERSE_STEPS:
                speed_left  = -150
                speed_right = -150
            else:
                if search_arc_dir >= 0:
                    speed_left  =  SEARCH_FAST
                    speed_right =  SEARCH_SLOW
                else:
                    speed_left  =  SEARCH_SLOW
                    speed_right =  SEARCH_FAST

            if arc_phase == 0 and search_step > 0:
                search_arc_dir *= -1
                print(f"  *** ARC FLIPPED → dir={search_arc_dir} ***")

    # ── Apply speeds ──────────────────────────────────────────────
    set_motors(speed_left, speed_right)