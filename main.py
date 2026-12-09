import pygame
import pymunk
import pymunk.pygame_util
import math
import json
import os
import zlib
import base64
from ui import UIElement, UIButton, UITextbox, ScrollView, UIDropdown, UISlider
from blocking_bot import BlockingBot

pygame.init()

# =====================================================================
# 1. GLOBAL CONSTANTS & CONFIGURATION
# =====================================================================
FIELD_INCHES = 144
FIELD_PIXELS = 900
SCALE = FIELD_PIXELS / FIELD_INCHES

UI_WIDTH = 340
WINDOW_WIDTH = FIELD_PIXELS + UI_WIDTH
WINDOW_HEIGHT = FIELD_PIXELS
# Initializing PyMunk (Physics collisions) 
space = pymunk.Space()
space.gravity = (0,0) #Gravity in (x,y) directions -bottom left is (0,0)- for top-down perspective

# Colors
RED, BLUE, GRAY, DARK, CYAN, WHITE = (255, 80, 80), (80, 80, 255), (200, 200, 200), (40, 40, 40), (0, 150, 255), (255, 255, 255)
LIGHT_GRAY, YELLOW, BLACK, GREEN, ORANGE = (160, 160, 160), (255, 220, 0), (0, 0, 0), (80, 200, 120), (255, 140, 0)
GRID_LIGHT, GRID_DARK = (220, 220, 220), (180, 180, 180)

FONT = pygame.font.SysFont("consolas", 18)
SMALL_FONT = pygame.font.SysFont("consolas", 14)

# File Paths
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

SETTINGS_FILE = os.path.join(BASE_DIR, "settings.json")
FIELD_FILE = os.path.join(BASE_DIR, "custom_field.txt")
DRIVE_FILE = os.path.join(BASE_DIR, "custom_drive.txt")

# =====================================================================
# 2. STATE OBJECTS (Robot & Simulator Classes)
# =====================================================================
class Robot:
    def __init__(self):
        # Physical Specs
        self.length = 16.25   
        self.track_width = 14.5  
        self.max_size = 18.0
        self.wheel_radius = 1.625
        self.wheel_circ = 2 * math.pi * self.wheel_radius
        self.max_rps = 450 / 60
        self.base_max_speed = self.wheel_circ * self.max_rps
        self.gear_in = 60 #Amount of teeth (36t, 60t, etc.). Gear attached to motor
        self.gear_out = 60 #Gear attached to wheel
        #Typical weight, 12-16lbs, for high-performing team. Should be changed to match the actual bot weight
        self.total_mass = 14.0
        #Intake
        self.has_intake = True
        self.intake_width = 6.7 #Width of roller (in), should be smaller than self.track_width
        self.intake_length = 3.0 #How far intake extends (in), creating an intake range
        self.intake_offset = 0.0 #Inches inside the chassis (0.0 = all the way in front)
        self.inventory = []
        self.max_capacity = 4
        self.intake_state = "off" #off / in / out
        #Outtake
        self.has_outtake = True
        self.outtake_width = 6.7
        self.outtake_length = 3.0
        self.outtake_offset = 0.0
        self.outtake_state = "off" #off / out
        #Delay from intake to score
        self.delay_flag = True
        self.timer_delay = 1
        # Real-World Screen Position (True State)
        self.x = FIELD_INCHES / 2
        self.y = FIELD_INCHES / 2
        self.angle = 0.0
        self.current_speed = 0.0

        # --- Rolling performance stats (for scaling the Blocking Bot to
        # THIS player's own driving style, instead of fixed difficulty
        # numbers -- see DEV_JOURNAL for the DDA/roguelike reasoning) ---
        # Uses simulation time (accumulated dt), not wall-clock time, so it
        # naturally freezes correctly while paused, same as the rest of the sim.
        self.sim_elapsed = 0.0
        self._stat_history = []        # [(t, speed_in_per_s, turn_rate_deg_per_s), ...]
        self.stat_window_seconds = 8.0 # longer horizon than blocking_bot.py's 0.5s
                                        # mistake-detection window -- this one is meant
                                        # to capture "how this player generally drives",
                                        # not instant-to-instant blips
        self.avg_speed = 0.0           # in/s, mean over the window
        self.avg_turn_rate = 0.0       # deg/s (unsigned magnitude), mean over the window
        self.has_enough_stats = False  # False until there's a real sample of data --
                                        # BlockingBot should fall back to preset defaults
                                        # until this flips True (the "cold start" problem)

        # Breadcrumb trail - a rolling record of places THIS robot has
        # actually been. Used by the blocker to route toward a proven
        # destination instead of guessing a direction from ray geometry.
        self.breadcrumbs = []  # [(t, x, y), ...]
        self.BREADCRUMB_SAMPLE_INTERVAL = 0.15  # seconds between recorded points -
                                                 # was 0.4, felt too sparse in testing
                                                 # (looked like "only 1 on the field").
                                                 # Note: this only advances while actively
                                                 # driving (drive mode, unpaused, not auton) -
                                                 # same gating as update_physics() itself, so
                                                 # pausing/switching modes mid-test will look
                                                 # like the trail froze, which is expected.
        self.BREADCRUMB_WINDOW_SECONDS = 12.0  # how far back to keep points
        self.BREADCRUMB_MIN_SPACING_IN = 6.0  # skip recording if the player
                                               # hasn't moved at least this far
                                               # since the last point - stops
                                               # sitting still/pacing in place
                                               # from packing the trail with
                                               # near-duplicate points
        self._last_breadcrumb_time = -999.0  # forces the very first sample immediately

        #Moment of inertia for solid rectangle box 
        moment = pymunk.moment_for_box(self.total_mass, (self.length * SCALE, self.track_width * SCALE))
        
        #Body used for physics calculations (Includes: mass, inertia, position, angle, velocity, torque, etc)
        self.body = pymunk.Body(self.total_mass, moment, body_type=pymunk.Body.DYNAMIC) #Dynamic means it moves/ can be interacted with
        #Starting cords so that PyMunk can match the body (back-end) to the shape (front-end) 
        self.body.position = (self.x * SCALE, self.y * SCALE)
        self.body.angle = math.radians(self.angle)

        self.shape = pymunk.Poly.create_box(self.body, (self.length * SCALE, self.track_width * SCALE))
        self.shape.friction = 0.3 #Can be changed

        space.add(self.body, self.shape)
        
        # Odometry Origin Anchor
        self.odom_origin_x = self.x
        self.odom_origin_y = self.y
        self.start_pose = (self.x, self.y, self.angle)

    def update_performance_stats(self, dt):
        """
        Call once per tick, AFTER PyMunk has resolved this tick's physics
        (i.e. after self.body.velocity/angular_velocity reflect what
        actually happened, not just what was commanded). Same principle
        as the Flaw 1 fix in blocking_bot.py: measure the REAL, physics-
        resolved motion, not the input the driver commanded, so a robot
        stuck against a wall doesn't get counted as "still moving fast."
        """
        self.sim_elapsed += dt

        actual_speed = self.body.velocity.length / SCALE          # in/s
        actual_turn_rate = abs(math.degrees(self.body.angular_velocity))  # deg/s

        self._stat_history.append((self.sim_elapsed, actual_speed, actual_turn_rate))

        # Trim anything older than the window -- same pattern as the
        # rolling speed history in blocking_bot.py, just a longer window
        cutoff = self.sim_elapsed - self.stat_window_seconds
        self._stat_history = [(t, s, tr) for (t, s, tr) in self._stat_history if t >= cutoff]

        if self._stat_history:
            self.avg_speed = sum(s for (_, s, _) in self._stat_history) / len(self._stat_history)
            self.avg_turn_rate = sum(tr for (_, _, tr) in self._stat_history) / len(self._stat_history)

        # Only trust these numbers once we've actually seen a reasonable
        # chunk of the window -- otherwise a blocker enabled 0.2s into a
        # match would scale itself off almost no data. Half the window is
        # a reasonable, easy-to-explain threshold; tune if it feels off.
        self.has_enough_stats = self.sim_elapsed >= (self.stat_window_seconds / 2)

    def update_breadcrumb_trail(self):
        """
        Call once per tick, alongside update_performance_stats(). Records
        this robot's own position every BREADCRUMB_SAMPLE_INTERVAL seconds,
        keeping only the last BREADCRUMB_WINDOW_SECONDS worth of points.
        """
        if self.sim_elapsed - self._last_breadcrumb_time >= self.BREADCRUMB_SAMPLE_INTERVAL:
            if not self.breadcrumbs:
                should_record = True
            else:
                _, last_x, last_y = self.breadcrumbs[-1]
                should_record = math.hypot(self.x - last_x, self.y - last_y) >= self.BREADCRUMB_MIN_SPACING_IN
            if should_record:
                self.breadcrumbs.append((self.sim_elapsed, self.x, self.y))
            self._last_breadcrumb_time = self.sim_elapsed

        cutoff = self.sim_elapsed - self.BREADCRUMB_WINDOW_SECONDS
        self.breadcrumbs = [(t, x, y) for (t, x, y) in self.breadcrumbs if t >= cutoff]

    def reset_to_start(self):
        self.x, self.y, self.angle = self.start_pose
        self.odom_origin_x, self.odom_origin_y = self.x, self.y
        #Teleport body to starting cords
        self.body.position = (self.x * SCALE, self.y * SCALE)
        self.body.angle = math.radians(self.angle)
        self.body.velocity = (0, 0)
        self.body.angular_velocity = 0

    def reset_to_center(self):
        self.x, self.y, self.angle = FIELD_INCHES / 2, FIELD_INCHES / 2, 0.0
        self.odom_origin_x, self.odom_origin_y = self.x, self.y
        #Teleport body to center cords
        self.body.position = (self.x * SCALE, self.y * SCALE)
        self.body.angle = math.radians(self.angle)
        self.body.velocity = (0, 0)
        self.body.angular_velocity = 0

    def get_odom_pose(self):
        return self.x - self.odom_origin_x, self.y - self.odom_origin_y

    
    def calculate_max_speed(self, cartridge_color):
        rpm_map = {"red": 100.0, "green": 200.0, "blue": 600.0}
        base_rpm = rpm_map.get(cartridge_color, 200.0) #default to 200 if cant find key in dict
        gear_ratio = self.gear_in / float(self.gear_out) if self.gear_out > 0 else 1.0
        self.output_rpm = base_rpm * gear_ratio
        max_rps = self.output_rpm / 60.0
        self.base_max_speed = self.wheel_circ * max_rps

# Default key for each rebindable action. Settings fall back to these, and
# "Reset keys" in Settings puts them back.
DEFAULT_KEYBINDS = {
    "intake_in": pygame.K_e,
    "intake_out": pygame.K_f,
    "outtake_score": pygame.K_q,
    "load_piece": pygame.K_g,
    "arcade_fwd": pygame.K_w, "arcade_back": pygame.K_s,
    "arcade_left": pygame.K_a, "arcade_right": pygame.K_d,
    "tank_left_fwd": pygame.K_i, "tank_left_back": pygame.K_k,
    "tank_right_fwd": pygame.K_l, "tank_right_back": pygame.K_j,
}

# Gamepad axis and button numbers, as pygame reports them for a real V5
# Controller plugged in over USB (checked by pushing every stick and button).
# Sticks are axes where up is negative and can't be re-assigned. The four
# button actions can be changed on the Settings page (click, then press).
# The default buttons follow the team robot's driver code (main.cpp, opcontrol),
# so practicing here builds the same habits: A grabs, X releases, R1 scores and
# L2 goes to the match loader. The robot has no intake or outtake as such, so
# A and X stand in for them here. L1, R2 and Y (the shifter) have no match yet.
GAMEPAD = {
    "left_x": 0, "left_y": 1, "right_x": 2, "right_y": 3,
    "intake_in": 1,        # A  (robot: grab toggle)
    "intake_out": 3,       # X  (robot: release toggle)
    "outtake_score": 5,    # R1 (robot: score and release)
    "load_piece": 6,       # L2 (robot: match loader)
}
GAMEPAD_BUTTON_ACTIONS = ("intake_in", "intake_out", "outtake_score", "load_piece")
DEFAULT_GAMEPAD_BUTTONS = {a: GAMEPAD[a] for a in GAMEPAD_BUTTON_ACTIONS}

class SimulatorState:
    def __init__(self):
        self.current_mode = "drive" # drive / edit / studio
        self.current_page = "edit 1" #studio 1 / studio 2 / edit 1 / edit 2
        self.paused = False
        self.paused_sub_menu = "main" # main / settings
        self.remapping_key = None
        self.remapping_pad = None    # action waiting for a controller button press
        self.auton_mode = False
        # Cycles with the V key in Drive mode - see DEBUG_VIEW_MODES below.
        # For DEV_JOURNAL screenshots: "calc" = just the existing rays/
        # view-line/breadcrumbs, "grid" = just the new occupancy grid,
        # "all" = both at once.
        self.debug_view_mode = "calc"
        self.auton_running = False
        self.resizing_shape = False
        self.dragging_speed_slider = False
        self.dragging_turn_slider = False
        self.settings = {
            "input_mode": "keyboard",   
            "speed_scale": 1.0,
            "turn_scale": 1.0,
            "intake_rev_velocity": 30.0, #Reverse intake ejection speed
            "outtake_velocity": 15.0, 
            "field_source": "image",    
            "drive_mode": "arcade",   # the team robot drives arcade: left stick forward, right stick turn
            "motor_cartridge": "green", #(red, green, blue)
            "blocker_difficulty": "medium",
            "blocker_style": "attack",
            "intake_control_mode": "toggle",#Hold or toggle
            "outtake_control_mode": "toggle", #Hold or toggle
            "alliance": "red",        # which side the user's robot plays for (red / blue)
            "drive_curve": "linear",  # linear or cubic, how stick movement turns into power (controller only)
            "slew": True,             # ramp up to full speed like the robot does (arcade and custom drive)
            "keybinds": dict(DEFAULT_KEYBINDS)
        }
        self.drive_config = {
            "forward_axis": 1, "turn_axis": 0, "left_axis": 1, "right_axis": 3,
            "invert_forward": -1, "invert_turn": 1, "invert_left": -1, "invert_right": -1
        }
        self.shapes = []
        
        # Editor Selection tracking
        self.selected_shape_idx = None
        self.dragging_shape = False
        self.drag_offset_x = 0
        self.drag_offset_y = 0
        self.dragging_robot = False
        self.robot_drag_offset_x = 0.0
        self.robot_drag_offset_y = 0.0
        self.dragging_blocker = False
        self.blocker_drag_offset_x = 0.0
        self.blocker_drag_offset_y = 0.0
        self.dragging_home_point = False
        self.home_drag_offset_x = 0.0
        self.home_drag_offset_y = 0.0
        self.dragging_defend_radius = False
        self.confirm_action = None   # open confirm pop-up: dict with title, sub, yes_label, on_yes
        self.code_dialog = None      # open Share / Import code pop-up (a dict), or None
        self.rename_action = None    # open rename pop-up: dict with the entry and the text typed so far
        # Multi-select (Edit mode): drag a box on empty field to grab every
        # shape it touches, then drag any one of them to move the whole group.
        self.multi_selected = []
        self.marquee_start = None   # (x, y) in field inches while box is being dragged
        self.marquee_end = None
        self.dragging_group = False
        self.group_anchor = (0.0, 0.0)
        self.group_origins = {}     # shape index -> (x, y) when the group drag started
        self.active_textbox = None
        self.textbox_value = ""
        self.add_shape_dropdown_open = False
        self.add_shape_type = "rect"  


# Instantiate our unified states
bot = Robot()
sim = SimulatorState()

blocker = BlockingBot(space, SCALE, FIELD_INCHES)
blocker.start_angle = 0.0   # which way the Blocker faces at its start spot, in degrees

def apply_blocker_start():
    # Puts the Blocker on its saved start spot, facing its saved direction,
    # and stops any movement it had
    blocker.x, blocker.y = blocker.start_x, blocker.start_y
    blocker.angle = blocker.start_angle
    blocker.body.position = (blocker.x * SCALE, blocker.y * SCALE)
    blocker.body.angle = math.radians(blocker.angle)
    blocker.body.velocity = (0, 0)
    blocker.body.angular_velocity = 0
bot.shape.collision_type = blocker.COLLISION_TYPE_PLAYER
blocker.register_collision_handler()

# =====================================================================
# 3. DATA PERSISTENCE (IO Systems)
# =====================================================================
def load_all_data():
    if os.path.exists(SETTINGS_FILE):
        try:
            with open(SETTINGS_FILE, "r") as f:
                loaded_data = json.load(f)
                if "keybinds" in loaded_data:
                    sim.settings["keybinds"].update(loaded_data["keybinds"])
                    del loaded_data["keybinds"]
                saved_pad = loaded_data.pop("gamepad", None)
                if isinstance(saved_pad, dict):
                    for action in GAMEPAD_BUTTON_ACTIONS:
                        if isinstance(saved_pad.get(action), int):
                            GAMEPAD[action] = saved_pad[action]
                sim.settings.update(loaded_data)
                bot.gear_in = sim.settings.get("gear_in", bot.gear_in)
                bot.gear_out = sim.settings.get("gear_out", bot.gear_out)
                bot.total_mass = sim.settings.get("total_mass", bot.total_mass)
                bot.wheel_radius = sim.settings.get("wheel_radius", bot.wheel_radius)
                bot.has_intake = sim.settings.get("has_intake", bot.has_intake)
                bot.intake_length = sim.settings.get("intake_length", bot.intake_length)
                bot.intake_width = sim.settings.get("intake_width", bot.intake_width)
                bot.wheel_circ = 2 * math.pi * bot.wheel_radius
                bot.intake_offset = sim.settings.get("intake_offset", bot.intake_offset)
                bot.max_capacity = sim.settings.get("max_capacity", 4)
                bot.has_outtake = sim.settings.get("has_outtake", bot.has_outtake)
                bot.outtake_length = sim.settings.get("outtake_length", bot.outtake_length)
                bot.outtake_width = sim.settings.get("outtake_width", bot.outtake_width)
                bot.outtake_offset = sim.settings.get("outtake_offset", bot.outtake_offset)
                bot.timer_delay = sim.settings.get("timer_delay", bot.timer_delay)
                bot.delay_flag = sim.settings.get("delay_flag", bot.delay_flag)

        except: pass
    if os.path.exists(DRIVE_FILE):
        try:
            with open(DRIVE_FILE, "r") as f:
                sim.drive_config.update(json.load(f))
        except: pass
        
    if os.path.exists(FIELD_FILE):
        with open(FIELD_FILE, "r") as f:
            for line in f:
                parts = line.strip().split()
                if not parts: continue
                tag = parts[0]
                
                if tag == "RECT" and len(parts) >= 9:
                    b_type = parts[9] if len(parts) >= 10 else "static"
                    m_val = float(parts[10]) if len(parts) >= 11 else 1.0
                    fric_val = float(parts[11]) if len(parts) >= 12 else 0.5
                    elas_val = float(parts[12]) if len(parts) >= 13 else 0.0
                    is_over = bool(int(parts[13])) if len(parts) >= 14 else False
                    _, x, y, w, h, ang, r, g, b = parts[:9]
                    rect_shape = {"type": "rect", "x": float(x), "y": float(y),
                                  "w": float(w), "h": float(h),
                                  "angle": float(ang),
                                  "color": (int(r), int(g), int(b)),
                                  "body_type": b_type, "mass": m_val,
                                  "friction": fric_val, "elasticity": elas_val,
                                  "is_overpass": is_over}
                    # Older files have no 15th value, which means the default (back)
                    if len(parts) >= 15 and parts[14] in GOAL_SCORE_MODES:
                        rect_shape["score_from"] = parts[14]
                    sim.shapes.append(rect_shape)
                elif tag == "CIRC" and len(parts) >= 7:
                    b_type = parts[7] if len(parts) >= 8 else "dynamic"
                    m_val = float(parts[8]) if len(parts) >= 9 else 1.0
                    fric_val = float(parts[9]) if len(parts) >= 10 else 0.5
                    elas_val = float(parts[10]) if len(parts) >= 11 else 0.0
                    is_over = bool(int(parts[11])) if len(parts) >= 12 else False
                    _, x, y, radius, r, g, b = parts[:7]
                    sim.shapes.append({"type": "circ", "x": float(x), "y": float(y), 
                                       "radius": float(radius), 
                                       "color": (int(r), int(g), int(b)),
                                       "body_type": b_type, "mass": m_val,
                                       "friction": fric_val, "elasticity": elas_val,
                                       "is_overpass": is_over})
                elif tag == "ROBOT_START" and len(parts) == 4:
                    _, x, y, ang = parts
                    bot.start_pose = (float(x), float(y), float(ang))
                    bot.x, bot.y, bot.angle = bot.start_pose
                elif tag == "BLOCKER_START" and len(parts) in (3, 4):
                    # The 4th number (facing) is missing in older files, so it defaults to 0
                    x, y = parts[1], parts[2]
                    blocker.start_x, blocker.start_y = float(x), float(y)
                    blocker.start_angle = float(parts[3]) if len(parts) == 4 else 0.0
                    # Blocker's body already exists at this point (unlike
                    # bot's own load branch, which relies on a later reset
                    # call), so it can be put on its start spot right away
                    apply_blocker_start()
                elif tag == "HOME_POINT" and len(parts) == 3:
                    _, hx, hy = parts
                    blocker.set_home_point(float(hx), float(hy))
                elif tag == "DEFEND_RADIUS" and len(parts) == 2:
                    blocker.set_defend_radius(float(parts[1]))

#===Toast messages===
# Small red pill that slides in from the right edge of the field, sits for a
# moment, then slides back out. For "that didn't happen" moments (nothing
# left to undo, nothing selected) so a key press never feels dead. One at a
# time on purpose - a new message replaces the old one instead of stacking.
TOAST_SLIDE_MS = 220
TOAST_HOLD_MS = 1800
current_toast = None

def show_toast(text):
    global current_toast
    now = pygame.time.get_ticks()
    if current_toast is not None and current_toast["text"] == text:
        # Same message again (like mashing Ctrl+Z) - keep it on screen and
        # restart the hold instead of replaying the slide-in.
        elapsed = now - current_toast["start"]
        if elapsed < TOAST_SLIDE_MS * 2 + TOAST_HOLD_MS:
            current_toast["start"] = now - TOAST_SLIDE_MS
            return
    current_toast = {"text": text, "start": now}

def draw_toast():
    global current_toast
    if current_toast is None:
        return
    elapsed = pygame.time.get_ticks() - current_toast["start"]
    if elapsed >= TOAST_SLIDE_MS * 2 + TOAST_HOLD_MS:
        current_toast = None
        return
    if elapsed < TOAST_SLIDE_MS:
        p = elapsed / TOAST_SLIDE_MS
        shown = 1 - (1 - p) ** 3                       # eases in
    elif elapsed > TOAST_SLIDE_MS + TOAST_HOLD_MS:
        q = (elapsed - TOAST_SLIDE_MS - TOAST_HOLD_MS) / TOAST_SLIDE_MS
        shown = 1 - q ** 3                              # eases out
    else:
        shown = 1.0

    label = FONT.render(current_toast["text"], True, WHITE)
    w, h, margin = label.get_width() + 28, 36, 16
    x = FIELD_PIXELS - shown * (w + margin)
    y = FIELD_PIXELS - 70
    rect = pygame.Rect(int(x), y, w, h)
    # Clipped to the field so the slide doesn't smear over the sidebar
    screen.set_clip(pygame.Rect(0, 0, FIELD_PIXELS, WINDOW_HEIGHT))
    pygame.draw.rect(screen, (200, 50, 50), rect, border_radius=10)
    pygame.draw.rect(screen, (120, 20, 20), rect, 2, border_radius=10)
    screen.blit(label, (rect.x + 14, rect.y + (h - label.get_height()) // 2))
    screen.set_clip(None)

def delete_selected_shapes(confirmed=False):
    # One shape or the whole box-selected group. Shared by the Backspace key
    # and the sidebar Delete button so they can't drift apart. Highest index
    # first so popping one doesn't shift the ones still waiting.
    if sim.multi_selected:
        to_delete = sorted(sim.multi_selected, reverse=True)
    elif sim.selected_shape_idx is not None:
        to_delete = [sim.selected_shape_idx]
    else:
        return False

    # Wiping the whole field is the one delete that's easy to do by accident
    # (Ctrl+A then Backspace), so it asks first. Anything smaller just goes.
    on_field = {i for i, s in enumerate(sim.shapes) if not s.get("stored", False)}
    if not confirmed and len(to_delete) > 1 and on_field <= set(to_delete):
        ask_confirm(f"Delete all {len(to_delete)} shapes on the field?",
                    "You can bring them back with Ctrl+Z.", "Delete all (Y)",
                    lambda: delete_selected_shapes(confirmed=True))
        return True

    for idx in to_delete:
        removed_s = sim.shapes.pop(idx)
        if "body" in removed_s and removed_s["body"] in space.bodies:
            space.remove(removed_s["body"])
        if "pymunk_shape" in removed_s and removed_s["pymunk_shape"] in space.shapes:
            space.remove(removed_s["pymunk_shape"])
    sim.selected_shape_idx = None
    sim.multi_selected = []
    save_field_data()
    sync_custom_obstacles_to_physics()
    return True

#===Undo for field shapes (Edit mode)===
# Instead of saving a snapshot at every place the shapes can change (drag,
# resize, delete, add, sidebar boxes, group moves), the loop just compares
# the shapes to the last saved copy once nothing is being dragged. Any
# difference becomes one undo step, so a whole drag is one step instead of
# hundreds, and new ways of editing shapes get undo for free.
UNDO_LIMIT = 50
GROUP_ROTATE_STEP_DEG = 15.0
undo_stack = []
redo_stack = []     # states undone with Ctrl+Z, replayable with Ctrl+Y
undo_last_state = None

def snapshot_shapes():
    # Copies of each shape minus the live physics objects, which get rebuilt
    # by sync_custom_obstacles_to_physics() after a restore.
    snap = []
    for s in sim.shapes:
        d = {k: v for k, v in s.items() if k not in ("body", "pymunk_shape")}
        if isinstance(d.get("color"), list):
            d["color"] = tuple(d["color"])
        snap.append(d)
    return snap

# The field as it was when Drive mode began (or a map was loaded), so every
# match can start from the same layout. Playing moves and uses up pieces for
# real, and without this the only way back to a fresh field was reloading it.
match_field = None

def remember_match_field():
    global match_field
    snap = []
    for sh in snapshot_shapes():
        # Held pieces, goal stacks and timers are leftovers of play, not layout
        for k in ("stored", "travel_timer", "stack", "left", "tstate", "touched", "tprev"):
            sh.pop(k, None)
        snap.append(sh)
    match_field = snap

def restore_match_field():
    if match_field is None:
        return
    sim.shapes[:] = [dict(sh) for sh in match_field]
    sim.selected_shape_idx = None
    sim.multi_selected = []
    bot.inventory.clear()   # whatever the robot held is back on the field
    sync_custom_obstacles_to_physics()

def gesture_in_progress():
    if (sim.dragging_shape or sim.resizing_shape or sim.dragging_group
            or sim.marquee_start is not None or sim.dragging_robot
            or sim.dragging_blocker or sim.dragging_home_point
            or sim.dragging_defend_radius):
        return True
    # A sidebar box that's still being typed in counts too, so typing "12.5"
    # is one step instead of one per keystroke.
    if sim.current_page == "edit 1":
        for box in edit_shape_txt + edit_robot_ui:
            if getattr(box, "is_active", False):
                return True
    return False

def track_shape_undo():
    global undo_last_state
    if sim.current_mode != "edit":
        # Drive mode moves dynamic objects around for real, so history from
        # before it would no longer match the field. Start fresh next time.
        undo_stack.clear()
        redo_stack.clear()
        undo_last_state = None
        return
    if undo_last_state is None:
        undo_last_state = snapshot_shapes()
        return
    if gesture_in_progress():
        return
    now = snapshot_shapes()
    if now != undo_last_state:
        undo_stack.append(undo_last_state)
        if len(undo_stack) > UNDO_LIMIT:
            undo_stack.pop(0)
        undo_last_state = now
        # A brand new edit starts a new timeline - whatever was undone before
        # it can't be replayed on top of it
        redo_stack.clear()

def restore_shape_snapshot(snap):
    global undo_last_state
    sim.shapes[:] = [dict(d) for d in snap]
    sim.selected_shape_idx = None
    sim.multi_selected = []
    # Restored pieces are fresh copies, so the robot's bag has to point at
    # them. Whatever was marked as held in that snapshot goes back in the bag.
    bot.inventory[:] = [sh for sh in sim.shapes if sh.get("stored", False)]
    undo_last_state = snapshot_shapes()
    save_field_data()
    sync_custom_obstacles_to_physics()

def undo_shape_change():
    if gesture_in_progress():
        return
    track_shape_undo()   # fold in any edit from this same frame first
    if not undo_stack:
        show_toast("No more undo")
        return
    redo_stack.append(snapshot_shapes())
    restore_shape_snapshot(undo_stack.pop())

def redo_shape_change():
    if gesture_in_progress():
        return
    track_shape_undo()
    if not redo_stack:
        show_toast("No more redo")
        return
    undo_stack.append(snapshot_shapes())
    restore_shape_snapshot(redo_stack.pop())

def select_all_shapes():
    idxs = [i for i, s in enumerate(sim.shapes) if not s.get("stored", False)]
    if not idxs:
        show_toast("No shapes to select")
        return
    if len(idxs) == 1:
        sim.selected_shape_idx = idxs[0]
        sim.multi_selected = []
    else:
        sim.selected_shape_idx = None
        sim.multi_selected = idxs

#===Confirm pop-up===
# One reusable "are you sure?" box for anything that can't be taken back with
# a single click (wiping the field, loading a map over the current one).
def ask_confirm(title, sub, yes_label, on_yes):
    sim.confirm_action = {"title": title, "sub": sub, "yes_label": yes_label, "on_yes": on_yes}

def confirm_dialog_rects():
    sub_w = SMALL_FONT.size(sim.confirm_action["sub"])[0] if sim.confirm_action else 0
    box = pygame.Rect(0, 0, max(460, sub_w + 60), 190)
    box.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
    cancel = pygame.Rect(box.x + 30, box.bottom - 66, 190, 42)
    yes = pygame.Rect(box.right - 220, box.bottom - 66, 190, 42)
    return box, cancel, yes

def close_confirm_dialog(do_it):
    action = sim.confirm_action
    sim.confirm_action = None
    if do_it and action is not None:
        action["on_yes"]()

def handle_confirm_event(event):
    # While the pop-up is open it gets every click and key, nothing behind
    # it reacts. Esc/N/Cancel back out, Y/the red button go ahead. Enter is
    # left alone on purpose so a stray Enter can't do something destructive.
    _, cancel, yes = confirm_dialog_rects()
    if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
        if yes.collidepoint(event.pos):
            close_confirm_dialog(True)
        elif cancel.collidepoint(event.pos):
            close_confirm_dialog(False)
    elif event.type == pygame.KEYDOWN:
        if event.key in (pygame.K_ESCAPE, pygame.K_n):
            close_confirm_dialog(False)
        elif event.key == pygame.K_y:
            close_confirm_dialog(True)

def draw_confirm_dialog():
    if sim.confirm_action is None:
        return
    dim = pygame.Surface((WINDOW_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA)
    dim.fill((0, 0, 0, 140))
    screen.blit(dim, (0, 0))

    box, cancel, yes = confirm_dialog_rects()
    pygame.draw.rect(screen, (32, 32, 38), box, border_radius=12)
    pygame.draw.rect(screen, (90, 90, 100), box, 2, border_radius=12)
    title = FONT.render(sim.confirm_action["title"], True, WHITE)
    screen.blit(title, (box.centerx - title.get_width() // 2, box.y + 28))
    sub = SMALL_FONT.render(sim.confirm_action["sub"], True, LIGHT_GRAY)
    screen.blit(sub, (box.centerx - sub.get_width() // 2, box.y + 62))

    mx, my = pygame.mouse.get_pos()
    for rect, label, base, hover in (
        (cancel, "Cancel (Esc)", (70, 70, 80), (95, 95, 108)),
        (yes, sim.confirm_action["yes_label"], (170, 45, 45), (210, 65, 65)),
    ):
        pygame.draw.rect(screen, hover if rect.collidepoint(mx, my) else base, rect, border_radius=8)
        text = SMALL_FONT.render(label, True, WHITE)
        screen.blit(text, (rect.centerx - text.get_width() // 2, rect.centery - text.get_height() // 2))

#===Practice maps (Pause menu > Load Field)===
def _rect(x, y, w, h, color=(150, 150, 150), body="static"):
    return {"type": "rect", "x": x, "y": y, "w": w, "h": h, "angle": 0.0, "color": color,
            "body_type": body, "mass": 1.0, "friction": 0.5, "elasticity": 0.0, "is_overpass": False}

def _piece(x, y, r=3.5, color=(255, 80, 80)):
    # A loose game piece the robot can push around
    return {"type": "circ", "x": x, "y": y, "radius": r, "color": color,
            "body_type": "dynamic", "mass": 1.0, "friction": 0.5, "elasticity": 0.0, "is_overpass": False}

#===Override field (2026-27) - built from the official Appendix A drawing===
# The drawing is 140.4 inches wall to wall and the sim field is 144, so the
# element spots were moved onto the sim's 24 inch tile lines (24, 48, 72, 96,
# 120). That is a shift of under half an inch. Sizes are kept as drawn.
# The sim's origin is the bottom-left corner, same as the drawing, so the
# field below reads like the drawing does: red on the left, blue on the right.
def _goal_pair(cx, cy, color=(150, 150, 150)):
    # A goal is two shapes: a solid base the robot can't drive through
    # (5.6 in, the drawing's 5.61) and the slightly bigger goal zone on top
    # that catches pieces. Both are centered on the same point.
    return [_rect(cx - 2.8, cy - 2.8, 5.6, 5.6, color=color),
            _rect(cx - 2.9, cy - 2.9, 5.8, 5.8, color=(150, 150, 150), body="goal")]

def _loader(x, y, color):
    # 3.7 x 4 in, pushed up against the side wall, holding 6 pieces
    sh = _rect(x, y, 3.7, 4.0, color=color, body="loader")
    sh["mass"] = 6.0
    return sh

def _toggle(x, y, w, h):
    # Centered on the wall's midpoint, with about 3 in reaching onto the field
    return _rect(x, y, w, h, color=(255, 220, 0), body="toggle")

def _override_shapes():
    red, blue, yellow = (255, 80, 80), (80, 80, 255), (255, 220, 0)
    shapes = []
    # Goals: 2 red, 2 blue, 4 short neutral, and the center (midfield) goal
    for cx, cy in ((24, 48), (48, 24)):
        shapes += _goal_pair(cx, cy, red)
    for cx, cy in ((96, 120), (120, 96)):
        shapes += _goal_pair(cx, cy, blue)
    for cx, cy in ((48, 120), (24, 96), (120, 48), (96, 24), (72, 72)):
        shapes += _goal_pair(cx, cy)
    # Loaders: red pair on the left wall, blue pair on the right
    shapes += [_loader(0.0, 10.0, red), _loader(0.0, 130.0, red),
               _loader(140.3, 10.0, blue), _loader(140.3, 130.0, blue)]
    # Toggles: one in the middle of each wall
    shapes += [_toggle(59, -1, 26, 4), _toggle(59, 141, 26, 4),
               _toggle(-1, 59, 4, 26), _toggle(141, 59, 4, 26)]
    # Pieces: yellows sit on tile line crossings or touching a wall, and
    # every piece is centered on a tile line
    r = 1.6
    for x, y in ((72, 48), (48, 72)):
        shapes.append(_piece(x, y, r, red))
    for x, y in ((72, 96), (96, 72)):
        shapes.append(_piece(x, y, r, blue))
    for x, y in ((24, 24), (48, 48), (96, 96), (120, 120),
                 (48, r), (96, r), (48, 144 - r), (96, 144 - r),
                 (r, 48), (r, 96), (144 - r, 48), (144 - r, 96)):
        shapes.append(_piece(x, y, r, yellow))
    return shapes

# Gaps between obstacles are kept at 24 inches or more so a normal sized bot
# can always get through - these are for practice, not for getting stuck.
PRACTICE_MAPS = [
    {
        "name": "Practice drive - easy",
        "blurb": "Open field, 3 blocks, 4 pieces",
        "robot_start": (24.0, 24.0, 0.0),
        "blocker_start": (120.0, 120.0),
        "home": (120.0, 120.0),
        "shapes": [
            _rect(66, 66, 12, 12), _rect(30, 100, 12, 12), _rect(102, 30, 12, 12),
            _piece(48, 48), _piece(96, 96), _piece(48, 96), _piece(96, 48),
        ],
    },
    {
        "name": "Practice drive - medium",
        "blurb": "Center walls, corner blocks, 6 pieces",
        "robot_start": (24.0, 24.0, 0.0),
        "blocker_start": (100.0, 100.0),
        "home": (100.0, 100.0),
        "shapes": [
            _rect(20, 70, 40, 4), _rect(84, 70, 40, 4),
            _rect(70, 20, 4, 34), _rect(70, 90, 4, 34),
            _rect(118, 118, 16, 16), _rect(10, 118, 16, 16), _rect(118, 10, 16, 16),
            _piece(40, 40), _piece(108, 40), _piece(36, 108),
            _piece(60, 92), _piece(90, 52), _piece(110, 84),
        ],
    },
    {
        "name": "Practice drive - serpentine",
        "blurb": "S-curve lanes, 3 walls, 5 pieces",
        "robot_start": (24.0, 24.0, 0.0),
        "blocker_start": (120.0, 120.0),
        "home": (120.0, 120.0),
        "shapes": [
            # Three long walls with the opening on alternating sides, so the
            # robot has to make wide turns back and forth to get up the
            # field. Lanes are 30 inches wide and openings 48.
            _rect(0, 40, 96, 6), _rect(48, 76, 96, 6), _rect(0, 112, 96, 6),
            _piece(80, 22), _piece(120, 58), _piece(24, 96), _piece(110, 96), _piece(60, 130),
        ],
    },
    {
        # Weaving practice: a line of posts down the middle with one piece
        # tucked on the far side of each gap, so the robot has to swing wide
        # around a post to grab it. Posts are 32 inches apart.
        "name": "Practice drive - slalom",
        "blurb": "Weave 4 posts, 3 pieces to grab",
        "robot_start": (14.0, 72.0, 0.0),
        "blocker_start": (126.0, 126.0),
        "home": (126.0, 126.0),
        "shapes": [
            _rect(30, 68, 8, 8), _rect(62, 68, 8, 8), _rect(94, 68, 8, 8), _rect(126, 68, 8, 8),
            _piece(48, 92), _piece(80, 52), _piece(112, 92),
        ],
    },
    {
        # Draft of the 2026-27 Override field. The goal, loader and toggle
        # spots come from the official drawing. The 16 pieces are a practice
        # layout of my own, not the official starting setup.
        "name": "Override Test",
        "blurb": "Draft Override field: 9 goals, 4 loaders, 4 toggles",
        "robot_start": (10.0, 120.0, 0.0),
        "blocker_start": (72.0, 123.0),
        "blocker_angle": 270.0,
        "home": (130.0, 124.0),
        "defend_radius": 13.2,
        "shapes": _override_shapes(),
    },
]

def load_field_entry(m):
    # Replaces the whole field with a built-in map or a saved field. Copies
    # the shapes so the entry itself never gets edited by playing on it.
    sim.shapes[:] = [dict(sh) for sh in m["shapes"]]
    sim.selected_shape_idx = None
    sim.multi_selected = []
    # The old field's pieces are gone, so anything the robot was carrying
    # has to go too - otherwise it keeps a slot but has nothing to drop.
    bot.inventory.clear()
    bot.start_pose = m["robot_start"]
    bot.reset_to_start()
    blocker.start_x, blocker.start_y = m["blocker_start"]
    blocker.start_angle = m.get("blocker_angle", 0.0)
    apply_blocker_start()
    blocker.set_home_point(*m["home"])
    stop_match()
    if "defend_radius" in m:
        blocker.set_defend_radius(m["defend_radius"])
    save_field_data()
    sync_custom_obstacles_to_physics()
    remember_match_field()
    sim.paused = False
    sim.paused_sub_menu = "main"

def ask_load_field_entry(m):
    ask_confirm(f"Load '{m['name']}'?",
                "This replaces the current field. Ctrl+Z undoes it in Edit mode.",
                "Load field (Y)", lambda: load_field_entry(m))

#===Saved fields (Pause menu > Load Field > + Save current field)===
# The User's own fields, kept in saved_fields.json next to the sim so they
# survive restarts. Each one is a full copy of the field: shapes, robot start,
# Blocker start, Defend flag and ring size.
SAVED_FIELDS_FILE = os.path.join(BASE_DIR, "saved_fields.json")
MAX_SAVED_FIELDS = 8   # the list has no scrolling yet, so it's capped to fit the screen
saved_fields = []

def load_saved_fields_file():
    saved_fields.clear()
    if not os.path.exists(SAVED_FIELDS_FILE):
        return
    try:
        with open(SAVED_FIELDS_FILE, "r") as f:
            raw = json.load(f)
        for e in raw:
            shapes = []
            for sh in e["shapes"]:
                d = dict(sh)
                d["color"] = tuple(d["color"])   # JSON turns colors into lists
                shapes.append(d)
            saved_fields.append({
                "name": e["name"], "shapes": shapes,
                "robot_start": tuple(e["robot_start"]),
                "blocker_start": tuple(e["blocker_start"]),
                "blocker_angle": float(e.get("blocker_angle", 0.0)),
                "home": tuple(e["home"]),
                "defend_radius": float(e.get("defend_radius", blocker.DEFEND_ENGAGE_RADIUS_IN)),
            })
    except (OSError, ValueError, KeyError, TypeError):
        # A damaged file shouldn't stop the sim from starting
        saved_fields.clear()

def write_saved_fields_file():
    try:
        with open(SAVED_FIELDS_FILE, "w") as f:
            json.dump(saved_fields, f, indent=1)
        return True
    except OSError:
        return False

#===Field share codes===
# A field turned into one line of text so it can be pasted into a chat and
# loaded on someone else's computer. The text is only ever read as data (JSON),
# never run, and every number is checked on the way in, since a code can come
# from anyone. The "VEXF1" tag is the format version, so codes made now keep
# loading if the format grows later.
FIELD_CODE_PREFIX = "VEXF1:"
FIELD_CODE_MAX_CHARS = 20000        # a full field is well under 2000, so this is generous
FIELD_CODE_MAX_BYTES = 200000       # cap on the unpacked size, so a tiny code can't unpack into a huge one
FIELD_CODE_MAX_SHAPES = 150
# Which side of the robot can score into a goal: the back (the outtake), the
# front (the intake running backwards), or both. Some games let the intake
# score into a low goal, others only the outtake into a high one.
GOAL_SCORE_MODES = ("back", "front", "both")

def goal_score_from(g):
    m = g.get("score_from", "back")
    return m if m in GOAL_SCORE_MODES else "back"

FIELD_CODE_BODY_TYPES = ("static", "dynamic", "passthrough", "goal", "loader", "toggle")

def field_to_code(entry):
    def r1(v): return round(float(v), 1)
    shapes = []
    for sh in entry["shapes"]:
        col = [int(c) for c in sh["color"]]
        tail = [sh.get("body_type", "static"), r1(sh.get("mass", 1.0)),
                round(float(sh.get("friction", 0.5)), 2), round(float(sh.get("elasticity", 0.0)), 2),
                1 if sh.get("is_overpass", False) else 0]
        if sh["type"] == "rect":
            item = ["r", r1(sh["x"]), r1(sh["y"]), r1(sh["w"]), r1(sh["h"]),
                    r1(sh.get("angle", 0.0)), col] + tail
            # Only goals that differ from the default carry the extra value,
            # so codes for every other field stay exactly as they were
            if sh.get("body_type") == "goal" and goal_score_from(sh) != "back":
                item.append(goal_score_from(sh))
            shapes.append(item)
        else:
            shapes.append(["c", r1(sh["x"]), r1(sh["y"]), r1(sh["radius"]), col] + tail)
    payload = {"v": 1, "n": entry["name"],
               "r": [r1(v) for v in entry["robot_start"]],
               "b": [r1(v) for v in entry["blocker_start"]],
               "ba": r1(entry.get("blocker_angle", 0.0)),
               "h": [r1(v) for v in entry["home"]],
               "d": r1(entry.get("defend_radius", blocker.DEFEND_ENGAGE_RADIUS_IN)),
               "s": shapes}
    raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    packed = base64.urlsafe_b64encode(zlib.compress(raw, 9)).decode("ascii").rstrip("=")
    return FIELD_CODE_PREFIX + packed

def code_to_field(text):
    # Returns a field entry like the ones in saved_fields, or raises
    # ValueError with a short reason if the code isn't a good field.
    def num(v, lo, hi, what):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"{what} isn't a number")
        if v < lo or v > hi:
            raise ValueError(f"{what} is out of range")
        return float(v)
    def point(v, what):
        if not isinstance(v, list) or len(v) != 2:
            raise ValueError(f"{what} is broken")
        return (num(v[0], 0, FIELD_INCHES, what), num(v[1], 0, FIELD_INCHES, what))

    code = "".join(str(text).split())   # chat apps love adding spaces and line breaks
    if not code.startswith(FIELD_CODE_PREFIX):
        raise ValueError("That isn't a field code")
    if len(code) > FIELD_CODE_MAX_CHARS:
        raise ValueError("That code is too long")
    body = code[len(FIELD_CODE_PREFIX):]
    try:
        packed = base64.urlsafe_b64decode(body + "=" * (-len(body) % 4))
        d = zlib.decompressobj()
        raw = d.decompress(packed, FIELD_CODE_MAX_BYTES)
        too_big = bool(d.unconsumed_tail)
        data = None if too_big else json.loads(raw.decode("utf-8"))
    except (ValueError, zlib.error, UnicodeDecodeError):
        raise ValueError("That code is damaged")
    if too_big:
        raise ValueError("That code is too big")
    if not isinstance(data, dict) or data.get("v") != 1:
        raise ValueError("That code is from a different version")

    name = data.get("n")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("The field has no name")
    name = name.strip()[:MAX_FIELD_NAME_LEN]

    rs = data.get("r")
    if not isinstance(rs, list) or len(rs) != 3:
        raise ValueError("Robot start is broken")
    robot_start = (num(rs[0], 0, FIELD_INCHES, "Robot start"), num(rs[1], 0, FIELD_INCHES, "Robot start"),
                   num(rs[2], -720, 720, "Robot start") % 360.0)
    blocker_start = point(data.get("b"), "Blocker start")
    # Codes made before the Blocker could face a direction don't have this
    blocker_angle = num(data.get("ba", 0), -720, 720, "Blocker facing") % 360.0
    home = point(data.get("h"), "Blocker home")
    defend_radius = num(data.get("d"), blocker.DEFEND_MIN_RADIUS_IN, FIELD_INCHES * 0.5, "Defend radius")

    raw_shapes = data.get("s")
    if not isinstance(raw_shapes, list) or len(raw_shapes) > FIELD_CODE_MAX_SHAPES:
        raise ValueError("Too many shapes" if isinstance(raw_shapes, list) else "Shapes are broken")
    shapes = []
    for item in raw_shapes:
        if not isinstance(item, list) or not item or item[0] not in ("r", "c"):
            raise ValueError("A shape is broken")
        is_rect = item[0] == "r"
        if len(item) not in ((12, 13) if is_rect else (10,)):
            raise ValueError("A shape is broken")
        i = 1
        x = num(item[i], 0, FIELD_INCHES, "Shape position"); i += 1
        y = num(item[i], 0, FIELD_INCHES, "Shape position"); i += 1
        if is_rect:
            w = num(item[i], 0.5, FIELD_INCHES, "Shape size"); i += 1
            h = num(item[i], 0.5, FIELD_INCHES, "Shape size"); i += 1
            angle = num(item[i], -720, 720, "Shape angle") % 360.0; i += 1
        else:
            radius = num(item[i], 0.5, FIELD_INCHES * 0.5, "Shape size"); i += 1
        col = item[i]; i += 1
        if (not isinstance(col, list) or len(col) != 3
                or any(isinstance(c, bool) or not isinstance(c, int) or c < 0 or c > 255 for c in col)):
            raise ValueError("A shape color is broken")
        body_type = item[i]; i += 1
        if body_type not in FIELD_CODE_BODY_TYPES:
            raise ValueError("A shape type is broken")
        mass = num(item[i], 0.1, 100, "Shape mass"); i += 1
        friction = num(item[i], 0, 1, "Shape friction"); i += 1
        elasticity = num(item[i], 0, 1, "Shape bounce"); i += 1
        if item[i] not in (0, 1) or isinstance(item[i], bool):
            raise ValueError("A shape flag is broken")
        over = bool(item[i])
        common = {"color": tuple(col), "body_type": body_type, "mass": mass,
                  "friction": friction, "elasticity": elasticity, "is_overpass": over}
        if is_rect:
            if len(item) == 13:
                if item[12] not in GOAL_SCORE_MODES:
                    raise ValueError("A goal setting is broken")
                if body_type == "goal":
                    common["score_from"] = item[12]
            shapes.append({"type": "rect", "x": x, "y": y, "w": w, "h": h, "angle": angle, **common})
        else:
            shapes.append({"type": "circ", "x": x, "y": y, "radius": radius, **common})
    return {"name": name, "shapes": shapes, "robot_start": robot_start,
            "blocker_start": blocker_start, "blocker_angle": blocker_angle,
            "home": home, "defend_radius": defend_radius}

def capture_current_field(name):
    shapes = []
    for sh in snapshot_shapes():
        sh = dict(sh)
        sh.pop("stored", None)   # a piece the robot is holding mid-drive isn't part of the layout
        shapes.append(sh)
    return {"name": name, "shapes": shapes,
            "robot_start": tuple(bot.start_pose),
            "blocker_start": (blocker.start_x, blocker.start_y),
            "blocker_angle": blocker.start_angle,
            "home": (blocker.home_x, blocker.home_y),
            "defend_radius": blocker.defend_radius_in}

def action_save_current_field():
    if len(saved_fields) >= MAX_SAVED_FIELDS:
        show_toast(f"Field list is full ({MAX_SAVED_FIELDS} saved)")
        return
    used = {e["name"] for e in saved_fields}
    n = 1
    while f"My field {n}" in used:
        n += 1
    saved_fields.append(capture_current_field(f"My field {n}"))
    if not write_saved_fields_file():
        saved_fields.pop()
        show_toast("Couldn't save the field")
        return
    show_custom_tab_bottom()

def delete_saved_field(e):
    saved_fields.remove(e)
    if not write_saved_fields_file():
        # The file still has it, so keep the list matching the file
        saved_fields.append(e)
        show_toast("Couldn't delete the field")
    rebuild_maps_ui()

def ask_delete_saved_field(e):
    ask_confirm(f"Delete '{e['name']}'?", "This can't be undone.", "Delete (Y)",
                lambda: delete_saved_field(e))

#===Rename pop-up===
MAX_FIELD_NAME_LEN = 24   # about 185px in the list font, which fits the name button

def rename_dialog_rects():
    box = pygame.Rect(0, 0, 460, 210)
    box.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
    field = pygame.Rect(box.x + 30, box.y + 70, box.w - 60, 38)
    cancel = pygame.Rect(box.x + 30, box.bottom - 62, 190, 42)
    save = pygame.Rect(box.right - 220, box.bottom - 62, 190, 42)
    return box, field, cancel, save

def start_rename(e):
    sim.rename_action = {"entry": e, "text": e["name"]}
    pygame.key.set_repeat(400, 40)   # hold Backspace to keep deleting

def close_rename_dialog():
    sim.rename_action = None
    pygame.key.set_repeat()          # back to one key press per KEYDOWN

def commit_rename():
    act = sim.rename_action
    e, new_name = act["entry"], act["text"].strip()
    if not new_name:
        show_toast("Name can't be empty")
        return
    if new_name == e["name"]:
        close_rename_dialog()
        return
    taken = {x["name"].lower() for x in PRACTICE_MAPS + saved_fields if x is not e}
    if new_name.lower() in taken:
        show_toast("That name is already used")
        return
    old_name = e["name"]
    e["name"] = new_name
    if not write_saved_fields_file():
        e["name"] = old_name
        show_toast("Couldn't rename the field")
    close_rename_dialog()
    rebuild_maps_ui()

def handle_rename_event(event):
    # Same idea as the confirm box: while it's open it takes every click and
    # key. Enter saves, Esc cancels, typing fills the name.
    _, _, cancel, save = rename_dialog_rects()
    act = sim.rename_action
    if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
        if save.collidepoint(event.pos):
            commit_rename()
        elif cancel.collidepoint(event.pos):
            close_rename_dialog()
    elif event.type == pygame.KEYDOWN:
        if event.key == pygame.K_ESCAPE:
            close_rename_dialog()
        elif event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
            commit_rename()
        elif event.key == pygame.K_BACKSPACE:
            act["text"] = act["text"][:-1]
        elif (event.unicode and event.unicode.isprintable()
              and not (event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META))
              and len(act["text"]) < MAX_FIELD_NAME_LEN):
            act["text"] += event.unicode

def draw_rename_dialog():
    if sim.rename_action is None:
        return
    dim = pygame.Surface((WINDOW_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA)
    dim.fill((0, 0, 0, 140))
    screen.blit(dim, (0, 0))

    box, field, cancel, save = rename_dialog_rects()
    pygame.draw.rect(screen, (32, 32, 38), box, border_radius=12)
    pygame.draw.rect(screen, (90, 90, 100), box, 2, border_radius=12)
    title = FONT.render("Rename field", True, WHITE)
    screen.blit(title, (box.centerx - title.get_width() // 2, box.y + 22))

    pygame.draw.rect(screen, (18, 18, 24), field, border_radius=6)
    pygame.draw.rect(screen, YELLOW, field, 2, border_radius=6)
    typed = sim.rename_action["text"]
    label = FONT.render(typed, True, WHITE)
    screen.blit(label, (field.x + 10, field.centery - label.get_height() // 2))
    if (pygame.time.get_ticks() // 500) % 2 == 0:   # blinking cursor
        cx = field.x + 10 + label.get_width() + 2
        pygame.draw.line(screen, WHITE, (cx, field.y + 8), (cx, field.bottom - 8), 2)
    count = SMALL_FONT.render(f"{len(typed)}/{MAX_FIELD_NAME_LEN}", True, LIGHT_GRAY)
    screen.blit(count, (field.right - count.get_width(), field.bottom + 4))

    mx, my = pygame.mouse.get_pos()
    for rect, text, base, hover in (
        (cancel, "Cancel (Esc)", (70, 70, 80), (95, 95, 108)),
        (save, "Save (Enter)", (45, 130, 70), (65, 170, 95)),
    ):
        pygame.draw.rect(screen, hover if rect.collidepoint(mx, my) else base, rect, border_radius=8)
        t = SMALL_FONT.render(text, True, WHITE)
        screen.blit(t, (rect.centerx - t.get_width() // 2, rect.centery - t.get_height() // 2))

#===Share / Import code pop-ups===
# Share shows a saved field's code with Copy and Save-to-file buttons. Import
# takes a code from the clipboard (Ctrl+V or the Paste button) or from
# field_code.txt, checks it right away and only enables Import when it's good.
# The file route is there because the clipboard doesn't work on every computer.
FIELD_CODE_FILE = os.path.join(BASE_DIR, "field_code.txt")

def clipboard_put(text):
    try:
        if not pygame.scrap.get_init():
            pygame.scrap.init()
        pygame.scrap.put(pygame.SCRAP_TEXT, text.encode("utf-8"))
        return True
    except Exception:
        return False

def clipboard_get():
    try:
        if not pygame.scrap.get_init():
            pygame.scrap.init()
        raw = pygame.scrap.get(pygame.SCRAP_TEXT)
    except Exception:
        return None
    if not raw:
        return None
    return raw.decode("utf-8", "ignore").replace("\x00", "")

def read_code_file():
    try:
        with open(FIELD_CODE_FILE, "r", encoding="utf-8") as f:
            return f.read()
    except OSError:
        return None

def start_share(e):
    sim.code_dialog = {"mode": "share", "entry": e, "code": field_to_code(e), "msg": "", "ok": True}

def start_import():
    if len(saved_fields) >= MAX_SAVED_FIELDS:
        show_toast(f"Field list is full ({MAX_SAVED_FIELDS} saved)")
        return
    sim.code_dialog = {"mode": "import", "code": "", "field": None,
                       "msg": "Paste a field code with Ctrl+V", "ok": True}

def close_code_dialog():
    sim.code_dialog = None

def code_dialog_rects():
    d = sim.code_dialog
    box = pygame.Rect(0, 0, 580, 300)
    box.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
    area = pygame.Rect(box.x + 30, box.y + 66, box.w - 60, 120)
    if d["mode"] == "share":
        names = [("copy", "Copy code"), ("file", "Save to file"), ("close", "Close (Esc)")]
    else:
        names = [("paste", "Paste (Ctrl+V)"), ("file", "From file"),
                 ("close", "Cancel (Esc)"), ("import", "Import (Enter)")]
    gap = 10
    w = (box.w - 60 - gap * (len(names) - 1)) // len(names)
    buttons = [(k, pygame.Rect(box.x + 30 + i * (w + gap), box.bottom - 62, w, 42), label)
               for i, (k, label) in enumerate(names)]
    return box, area, buttons

def set_import_code(text):
    # Checks the code as soon as it arrives so the dialog can say what's in it
    d = sim.code_dialog
    d["code"] = "".join(text.split())
    try:
        d["field"] = code_to_field(d["code"])
        n = len(d["field"]["shapes"])
        d["msg"] = f"Ready: {d['field']['name']} ({n} shape{'s' if n != 1 else ''})"
        d["ok"] = True
    except ValueError as err:
        d["field"] = None
        d["msg"] = str(err)
        d["ok"] = False

def commit_import():
    d = sim.code_dialog
    if d["field"] is None:
        show_toast("Paste a valid field code first")
        return
    if len(saved_fields) >= MAX_SAVED_FIELDS:
        show_toast(f"Field list is full ({MAX_SAVED_FIELDS} saved)")
        return
    entry = d["field"]
    # A name that's already taken gets a number on the end, kept inside the cap
    taken = {x["name"].lower() for x in PRACTICE_MAPS + saved_fields}
    base, n = entry["name"], 2
    while entry["name"].lower() in taken:
        suffix = f" {n}"
        entry["name"] = base[:MAX_FIELD_NAME_LEN - len(suffix)] + suffix
        n += 1
    saved_fields.append(entry)
    if not write_saved_fields_file():
        saved_fields.pop()
        show_toast("Couldn't save the field")
        return
    close_code_dialog()
    show_custom_tab_bottom()

def code_dialog_action(key):
    d = sim.code_dialog
    if key == "close":
        close_code_dialog()
    elif d["mode"] == "share":
        if key == "copy":
            if clipboard_put(d["code"]):
                d["msg"], d["ok"] = "Copied. Paste it into a chat to share.", True
            else:
                d["msg"], d["ok"] = "Couldn't reach the clipboard. Use Save to file.", False
        elif key == "file":
            try:
                with open(FIELD_CODE_FILE, "w", encoding="utf-8") as f:
                    f.write(d["code"] + "\n")
                d["msg"], d["ok"] = "Saved as field_code.txt next to the sim.", True
            except OSError:
                d["msg"], d["ok"] = "Couldn't save the file.", False
    else:
        if key == "paste":
            text = clipboard_get()
            if text is None:
                d["msg"], d["ok"] = "Clipboard is empty or unavailable. Try From file.", False
            else:
                set_import_code(text)
        elif key == "file":
            text = read_code_file()
            if text is None:
                d["msg"], d["ok"] = "No field_code.txt found next to the sim.", False
            else:
                set_import_code(text)
        elif key == "import":
            commit_import()

def handle_code_dialog_event(event):
    d = sim.code_dialog
    _, _, buttons = code_dialog_rects()
    if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
        for key, rect, _label in buttons:
            if rect.collidepoint(event.pos):
                code_dialog_action(key)
                break
    elif event.type == pygame.KEYDOWN:
        ctrl = event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)
        if event.key == pygame.K_ESCAPE:
            close_code_dialog()
        elif d["mode"] == "import" and event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
            commit_import()
        elif d["mode"] == "import" and ctrl and event.key == pygame.K_v:
            code_dialog_action("paste")

def wrap_code(text, width):
    return [text[i:i + width] for i in range(0, len(text), width)] or [""]

def draw_code_dialog():
    d = sim.code_dialog
    if d is None:
        return
    dim = pygame.Surface((WINDOW_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA)
    dim.fill((0, 0, 0, 140))
    screen.blit(dim, (0, 0))

    box, area, buttons = code_dialog_rects()
    pygame.draw.rect(screen, (32, 32, 38), box, border_radius=12)
    pygame.draw.rect(screen, (90, 90, 100), box, 2, border_radius=12)
    title_text = f"Share '{d['entry']['name']}'" if d["mode"] == "share" else "Import field code"
    title = FONT.render(title_text, True, WHITE)
    screen.blit(title, (box.centerx - title.get_width() // 2, box.y + 22))

    pygame.draw.rect(screen, (18, 18, 24), area, border_radius=6)
    pygame.draw.rect(screen, (90, 90, 100), area, 1, border_radius=6)
    if d["code"]:
        per_line = max(10, (area.w - 20) // SMALL_FONT.size("W")[0])
        lines = wrap_code(d["code"], per_line)
        max_lines = (area.h - 16) // (SMALL_FONT.get_height() + 2)
        if len(lines) > max_lines:
            lines = lines[:max_lines - 1] + [lines[max_lines - 1][:per_line - 3] + "..."]
        for i, line in enumerate(lines):
            t = SMALL_FONT.render(line, True, (190, 200, 215))
            screen.blit(t, (area.x + 10, area.y + 8 + i * (SMALL_FONT.get_height() + 2)))
    else:
        t = SMALL_FONT.render("Nothing pasted yet", True, (110, 110, 120))
        screen.blit(t, (area.x + 10, area.y + 8))

    if d["msg"]:
        color = (110, 220, 140) if d["ok"] else (255, 120, 120)
        t = SMALL_FONT.render(d["msg"], True, color)
        screen.blit(t, (box.x + 30, area.bottom + 12))

    mx, my = pygame.mouse.get_pos()
    for key, rect, label in buttons:
        if key == "import":
            enabled = d["field"] is not None
            base, hover = ((45, 130, 70), (65, 170, 95)) if enabled else ((55, 55, 60), (55, 55, 60))
        else:
            base, hover = (70, 70, 80), (95, 95, 108)
        pygame.draw.rect(screen, hover if rect.collidepoint(mx, my) else base, rect, border_radius=8)
        t = SMALL_FONT.render(label, True, WHITE if key != "import" or d["field"] is not None else (120, 120, 125))
        screen.blit(t, (rect.centerx - t.get_width() // 2, rect.centery - t.get_height() // 2))

def entry_blurb(e):
    n = len(e["shapes"])
    return e.get("blurb") or f"Saved field - {n} shape{'' if n == 1 else 's'}"

DUPLICATE_OFFSET_IN = 6.0   # one grid cell, so a copy never sits exactly on top of its original

def duplicate_selected_shapes():
    # Copies the selected shape (or the whole box-selected group) with every
    # property the original has - size, angle, color, physics type, mass,
    # friction, bounce, layer - and selects the copies so they can be dragged
    # straight away. Live physics objects are left out and rebuilt on sync.
    if sim.multi_selected:
        source_idxs = list(sim.multi_selected)
    elif sim.selected_shape_idx is not None:
        source_idxs = [sim.selected_shape_idx]
    else:
        return False

    # Copies go down and to the right, unless that would push any of them
    # off the field - then they go up and to the left instead.
    dx, dy = DUPLICATE_OFFSET_IN, -DUPLICATE_OFFSET_IN
    field = blocker.field_inches
    for i in source_idxs:
        s = sim.shapes[i]
        w = s["w"] if s["type"] == "rect" else s["radius"]
        h = s["h"] if s["type"] == "rect" else s["radius"]
        if s["type"] == "rect":
            right, bottom = s["x"] + w + dx, s["y"] + dy
        else:
            right, bottom = s["x"] + w + dx, s["y"] - h + dy
        if right > field or bottom < 0:
            dx, dy = -DUPLICATE_OFFSET_IN, DUPLICATE_OFFSET_IN
            break

    new_idxs = []
    for i in source_idxs:
        copy_s = {k: v for k, v in sim.shapes[i].items() if k not in ("body", "pymunk_shape", "stack", "left", "tstate", "touched", "tprev")}
        if isinstance(copy_s.get("color"), list):
            copy_s["color"] = tuple(copy_s["color"])
        copy_s["x"] += dx
        copy_s["y"] += dy
        sim.shapes.append(copy_s)
        new_idxs.append(len(sim.shapes) - 1)

    if len(new_idxs) == 1:
        sim.selected_shape_idx = new_idxs[0]
        sim.multi_selected = []
    else:
        sim.selected_shape_idx = None
        sim.multi_selected = new_idxs
    save_field_data()
    sync_custom_obstacles_to_physics()
    return True

NUDGE_STEP_IN = 1.0         # one arrow press
NUDGE_BIG_STEP_IN = 6.0     # Shift + arrow: one grid cell

def nudge_selected_shapes(dx, dy):
    # Arrow keys for the last inch of lining things up, which a mouse drag
    # can't do. Moves the one selected shape or the whole box-selected group
    # by the same amount, and stops the group at the field edge as one piece
    # (so a row of pins squeezed against a wall keeps its spacing).
    if sim.multi_selected:
        idxs = list(sim.multi_selected)
    elif sim.selected_shape_idx is not None:
        idxs = [sim.selected_shape_idx]
    else:
        return False

    # Same axis-aligned edges the box-select uses
    left = bottom = float("inf")
    right = top = float("-inf")
    for i in idxs:
        s = sim.shapes[i]
        if s["type"] == "rect":
            sl, sr, sb, st = s["x"], s["x"] + s["w"], s["y"], s["y"] + s["h"]
        else:
            sl, sr, sb, st = s["x"] - s["radius"], s["x"] + s["radius"], s["y"] - s["radius"], s["y"] + s["radius"]
        left, right = min(left, sl), max(right, sr)
        bottom, top = min(bottom, sb), max(top, st)

    field = blocker.field_inches
    # Clamp the step, not the position: a shape already hanging off the edge
    # (old saved field) can still be nudged back in without being yanked
    dx = max(-left, min(field - right, dx)) if dx else 0.0
    dy = max(-bottom, min(field - top, dy)) if dy else 0.0
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        show_toast("At the edge of the field")
        return False

    for i in idxs:
        sim.shapes[i]["x"] += dx
        sim.shapes[i]["y"] += dy
    save_field_data()
    sync_custom_obstacles_to_physics()
    return True

def rotate_selected_group(degrees):
    # Spins every multi-selected shape around the middle of the group, so the
    # layout turns as one piece instead of each shape twisting in place. A
    # rect's x/y is its bottom-left corner, so its center is what orbits and
    # the corner is recomputed from it afterward.
    if not sim.multi_selected:
        return
    centers = {}
    for i in sim.multi_selected:
        s = sim.shapes[i]
        if s["type"] == "rect":
            centers[i] = (s["x"] + s["w"] / 2, s["y"] + s["h"] / 2)
        else:
            centers[i] = (s["x"], s["y"])
    xs = [c[0] for c in centers.values()]
    ys = [c[1] for c in centers.values()]
    pivot_x = (min(xs) + max(xs)) / 2
    pivot_y = (min(ys) + max(ys)) / 2

    rad = math.radians(degrees)
    cos_a, sin_a = math.cos(rad), math.sin(rad)
    for i, (cx, cy) in centers.items():
        s = sim.shapes[i]
        dx, dy = cx - pivot_x, cy - pivot_y
        new_cx = pivot_x + dx * cos_a - dy * sin_a
        new_cy = pivot_y + dx * sin_a + dy * cos_a
        if s["type"] == "rect":
            s["x"] = new_cx - s["w"] / 2
            s["y"] = new_cy - s["h"] / 2
        else:
            s["x"], s["y"] = new_cx, new_cy
        s["angle"] = (s.get("angle", 0.0) + degrees) % 360.0
    save_field_data()

# Bottom to top. Drawing and clicking both follow this, so what you see on
# top is what you grab. Within one layer, the shape added last is on top.
SHAPE_LAYERS = ("passthrough", "static", "toggle", "loader", "goal", "dynamic")

def layer_rank(s):
    b = s.get("body_type", "static")
    return SHAPE_LAYERS.index(b) if b in SHAPE_LAYERS else 1

def shape_index_at(fx, fy):
    # Topmost shape under a field-inch point, or None. Same check the
    # single-click select always used, just pulled out so group drag can
    # ask "did the click land on one of the selected shapes" too.
    for i in sorted(range(len(sim.shapes)), key=lambda k: (layer_rank(sim.shapes[k]), k), reverse=True):
        s = sim.shapes[i]
        if s["type"] == "rect" and s["x"] <= fx <= s["x"] + s["w"] and s["y"] <= fy <= s["y"] + s["h"]:
            return i
        elif s["type"] == "circ" and (fx - s["x"])**2 + (fy - s["y"])**2 <= s["radius"]**2:
            return i
    return None

def shapes_touching_box(x1, y1, x2, y2):
    # Any shape whose bounding box overlaps the dragged box counts, so a
    # student doesn't have to swallow a whole object to grab it. Rotation is
    # ignored (rect angle only spins it visually around its center), which
    # keeps this matching how clicking already treats rects.
    left, right = min(x1, x2), max(x1, x2)
    bottom, top = min(y1, y2), max(y1, y2)
    hits = []
    for i, s in enumerate(sim.shapes):
        if s.get("stored", False):
            continue
        if s["type"] == "rect":
            sl, sr, sb, st = s["x"], s["x"] + s["w"], s["y"], s["y"] + s["h"]
        else:
            sl, sr, sb, st = s["x"] - s["radius"], s["x"] + s["radius"], s["y"] - s["radius"], s["y"] + s["radius"]
        if sl <= right and sr >= left and sb <= top and st >= bottom:
            hits.append(i)
    return hits

def defend_handle_pixel():
    # Grab handle for the Defend ring - sits on the ring's right edge, or
    # the left edge when the right one would fall off the field. Only the
    # distance from the flag matters when dragging, so the side is just
    # about keeping the handle on screen.
    side = 1 if blocker.home_x + blocker.defend_radius_in <= blocker.field_inches else -1
    hx = (blocker.home_x + side * blocker.defend_radius_in) * SCALE
    hy = FIELD_PIXELS - blocker.home_y * SCALE
    return hx, hy

def save_field_data():
    with open(FIELD_FILE, "w") as f:
        for s in sim.shapes:
            b_type = s.get("body_type", "static")
            mass_val = s.get("mass", 1.0)
            fric_val = s.get("friction", 0.5)
            elas_val = s.get("elasticity", 0.0)
            is_over = 1 if s.get("is_overpass", False) else 0
            if s["type"] == "rect":
                f.write(f"RECT {s['x']} {s['y']} {s['w']} {s['h']} {s['angle']} {s['color'][0]} {s['color'][1]} {s['color'][2]} {b_type} {mass_val} {fric_val} {elas_val} {is_over}" + (f" {goal_score_from(s)}" if b_type == "goal" else "") + "\n")
            elif s["type"] == "circ":
                f.write(f"CIRC {s['x']} {s['y']} {s['radius']} {s['color'][0]} {s['color'][1]} {s['color'][2]} {b_type} {mass_val} {fric_val} {elas_val} {is_over}\n")
        f.write(f"ROBOT_START {bot.start_pose[0]} {bot.start_pose[1]} {bot.start_pose[2]}\n")
        f.write(f"BLOCKER_START {blocker.start_x} {blocker.start_y} {blocker.start_angle}\n")
        f.write(f"HOME_POINT {blocker.home_x} {blocker.home_y}\n")
        f.write(f"DEFEND_RADIUS {blocker.defend_radius_in}\n")

def save_settings():
    try:
        sim.settings["gear_in"] = bot.gear_in
        sim.settings["gear_out"] = bot.gear_out
        sim.settings["total_mass"] = bot.total_mass
        sim.settings["wheel_radius"] = bot.wheel_radius
        sim.settings["has_intake"] = bot.has_intake
        sim.settings["intake_width"] = bot.intake_width
        sim.settings["intake_length"] = bot.intake_length
        sim.settings["intake_offset"] = bot.intake_offset
        sim.settings["max_capacity"] = bot.max_capacity
        sim.settings["has_outtake"] = bot.has_outtake
        sim.settings["outtake_width"] = bot.outtake_width
        sim.settings["outtake_length"] = bot.outtake_length
        sim.settings["outtake_offset"] = bot.outtake_offset
        sim.settings["delay_flag"] = bot.delay_flag
        sim.settings["timer_delay"] = bot.timer_delay
        sim.settings["gamepad"] = {a: GAMEPAD[a] for a in GAMEPAD_BUTTON_ACTIONS}
        with open(SETTINGS_FILE, "w") as f: json.dump(sim.settings, f)
    except Exception as e: 
        print(f"Error saving settings: {e}")
# Initial data payload configuration setup
load_all_data()
# The field file only sets the robot's saved start numbers. This moves the
# robot itself there, otherwise it sits in the middle until Reset is pressed.
bot.reset_to_start()
bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green"))
blocker.set_difficulty(sim.settings.get("blocker_difficulty", "medium"))
blocker.set_style(sim.settings.get("blocker_style", "attack"))
remember_match_field()

# =====================================================================
# 4. PHYSICS & MOVEMENT ENGINE
# =====================================================================
#===Gamepad (Controller input mode)===
# (The GAMEPAD table with the axis and button numbers is up top, next to DEFAULT_KEYBINDS.)
# 5 out of 127 is the dead zone the robot code defines (applyDeadband) but does
# not currently use. A stick that rests a hair off zero should not creep.
GAMEPAD_DEADZONE = 5.0 / 127.0

def drive_curve(v):
    # v is a stick position from -1 to 1. Linear is 1 to 1, which is how the
    # robot drives right now. Cubic is the robot's applyCubicPowerRamp (written
    # but switched off there): five parts cubed to one part straight, so small
    # pushes are gentler and full push is still full power.
    if sim.settings.get("drive_curve") == "cubic":
        return (5.0 * v ** 3 + v) / 6.0
    return v

# The robot does not jump to the speed you ask for. Its code lets forward take
# 0.25 s to go from stopped to full, and turning 0.3 s. Slowing down, and
# flipping direction, is instant. These numbers are copied from drivetrain.hpp.
SLEW_FORWARD_S = 0.25
SLEW_TURN_S = 0.3
slew_state = {"forward": 0.0, "turn": 0.0}

def slew_reset():
    slew_state["forward"] = slew_state["turn"] = 0.0

def slew_step(current, target, seconds, dt):
    # Same rule as the robot's slewStep: only speeding up (moving away from 0
    # in the same direction) is limited. Anything else lands on the target.
    speeding_up = abs(target) > abs(current) and target * current >= 0
    if not speeding_up:
        return target
    step = dt / seconds
    return current + max(-step, min(step, target - current))

def gamepad_axis(name):
    # Stick position from -1 to 1, 0 when there is no gamepad. The dead zone is
    # scaled out so the robot eases in from 0 instead of jumping to 8% speed.
    if joystick is None or GAMEPAD[name] >= joystick.get_numaxes():
        return 0.0
    v = joystick.get_axis(GAMEPAD[name])
    if abs(v) < GAMEPAD_DEADZONE:
        return 0.0
    return math.copysign(min(1.0, (abs(v) - GAMEPAD_DEADZONE) / (1.0 - GAMEPAD_DEADZONE)), v)

def gamepad_button(name):
    if joystick is None or GAMEPAD[name] >= joystick.get_numbuttons():
        return False
    return bool(joystick.get_button(GAMEPAD[name]))

def get_inputs(dt):
    max_speed = bot.base_max_speed * sim.settings["speed_scale"]
    left_speed, right_speed = 0.0, 0.0
    forward, turn, left, right = 0.0, 0.0, 0.0, 0.0
    in_down = out_down = score_down = False   # intake in / intake out / outtake buttons

    if sim.settings["input_mode"] == "keyboard":
        keys = pygame.key.get_pressed()
        kb = sim.settings["keybinds"]

        if sim.settings["drive_mode"] in ("arcade","custom"):
            if keys[kb["arcade_fwd"]]: forward += 1.0
            if keys[kb["arcade_back"]]: forward -= 1.0
            if keys[kb["arcade_right"]]: turn -= 1.0
            if keys[kb["arcade_left"]]: turn += 1.0
        if sim.settings["drive_mode"] == "tank":
            if keys[kb["tank_left_fwd"]]: left += 1.0
            if keys[kb["tank_left_back"]]: left -= 1.0
            if keys[kb["tank_right_back"]]: right -= 1.0
            if keys[kb["tank_right_fwd"]]: right += 1.0

        in_down, out_down, score_down = keys[kb["intake_in"]], keys[kb["intake_out"]], keys[kb["outtake_score"]]

    elif sim.settings["input_mode"] == "controller":
        # Same meaning as the keys, just analog: a gentle push drives slowly.
        # Stick up is negative, so it is flipped to make up = forward.
        if sim.settings["drive_mode"] == "tank":
            left = -drive_curve(gamepad_axis("left_y"))
            right = -drive_curve(gamepad_axis("right_y"))
        else:
            forward = -drive_curve(gamepad_axis("left_y"))
            turn = -drive_curve(gamepad_axis("right_x"))     # push right = turn right, like the D key
        in_down, out_down, score_down = gamepad_button("intake_in"), gamepad_button("intake_out"), gamepad_button("outtake_score")

    if sim.settings["drive_mode"] == "tank":
        left_speed = max(-1.0, min(1.0, left)) * max_speed
        right_speed = max(-1.0, min(1.0, right)) * max_speed
    else:
        forward = max(-1.0, min(1.0, forward))
        turn = max(-1.0, min(1.0, turn))
        if sim.settings.get("slew", True):
            forward = slew_state["forward"] = slew_step(slew_state["forward"], forward, SLEW_FORWARD_S, dt)
            turn = slew_state["turn"] = slew_step(slew_state["turn"], turn, SLEW_TURN_S, dt)
        else:
            slew_state["forward"], slew_state["turn"] = forward, turn
        # Same as the robot: forward and turn are just added, and a side that
        # asks for more than full power is capped at full power. Nothing scales
        # the other side down to match, so full forward with half turn keeps
        # one side at 100% and the other at 50%.
        left_speed = max(-1.0, min(1.0, forward + turn)) * max_speed
        right_speed = max(-1.0, min(1.0, forward - turn)) * max_speed

    # Hold mode: the intake runs only while the button is down. (Toggle mode is
    # handled when the button is pressed, in the event loop.)
    if sim.settings["intake_control_mode"] == "hold":
        if in_down:
            bot.intake_state = "in"
        elif out_down:
            bot.intake_state = "out"
        elif score_down:
            bot.outtake_state = "out"
        else:
            bot.intake_state = "off"

    return left_speed, right_speed

#Run 60 times a second, do all the collisions, calculations, and visual updates
def update_physics(left_speed, right_speed, dt):
    global descore_cooldown
    descore_cooldown = max(0.0, descore_cooldown - dt)
    bot.current_speed = (left_speed + right_speed) / 2.0 #Linear Velocity or average forward speed
    turn_multiplier = 40.0 * sim.settings.get("turn_scale", 1.0)
    omega = ((left_speed - right_speed) / bot.track_width)*turn_multiplier  #Difference 
    
    rad = bot.body.angle #Radians for PyMunk
    bot.body.velocity = (bot.current_speed * math.cos(rad) * SCALE, bot.current_speed * math.sin(rad) * SCALE) #Linear
    bot.body.angular_velocity = math.radians(omega) #If positive, spin counter-clockwise, else negative, spin clockwise

    for s in sim.shapes:
        if s.get("body_type") == "dynamic" and "body" in s and not s.get("stored",False):
            b = s["body"]
            
            # Read shape friction (0.0 - ice, 1.0 = rubber)
            fric = s.get("friction", 0.5)
            
            # Calculate floor resistance multiplier based on dt
            # High friction drops velocity faster, heavier mass resists stopping
            drag = max(0.0, 1.0 - (fric * 3.0 * dt)) #3.0 is a damping constant, change number to change the overal field to be more or less slippery
            
            # Apply floor resistance to both movement and spinning. 
            # If drag = 0.9, the object retains 90% of the initial velocity
            b.velocity = b.velocity * drag
            b.angular_velocity = b.angular_velocity * drag
    
    if bot.has_intake and bot.intake_state == "in" and len(bot.inventory) < bot.max_capacity:
        #Calculate intake zone box in world coordinates (inches)
        rad = math.radians(bot.angle)
        stick_out = max(0.0, bot.intake_length - bot.intake_offset)
        #Front center of chassis plus offset to intake center
        intake_center_dist = (bot.length / 2) + (stick_out / 2)
        intake_cx = bot.x + intake_center_dist * math.cos(rad)
        intake_cy = bot.y + intake_center_dist * math.sin(rad)

        # Over a goal that allows it, the intake takes its top piece out
        # instead of picking things up off the floor
        goal = goal_at(intake_cx, intake_cy)
        if goal is not None and goal.get("stack") and goal_score_from(goal) in ("front", "both"):
            if descore_cooldown <= 0.0:
                descore_from(goal)
        else:
            #Check collision with dynamic shapes
            for s in list(sim.shapes):
                if s.get("body_type") == "dynamic" and "body" in s and not s.get("stored",False):
                    dx = abs(s["x"] - intake_cx)
                    dy = abs(s["y"] - intake_cy)
                
                    reach = (bot.intake_length / 2) + 2.0
                    if dx < reach and dy < reach:
                        #Collect item means remove from PyMunk space (temporarily)
                        space.remove(s["body"])
                        for shape_ref in list(space.shapes):
                            if shape_ref.body == s["body"]:
                                space.remove(shape_ref)      
                                s["pymunk_shape"] = shape_ref
                        #Store in inventory 
                        s["stored"] = True
                        s["travel_timer"] = bot.timer_delay if bot.delay_flag else 0.0
                        bot.inventory.append(s)
                        break

    elif bot.has_intake and bot.intake_state == "out" and len(bot.inventory) > 0:
        rad = math.radians(bot.angle)
        stick_out = max(0.0, bot.intake_length - bot.intake_offset)
        spawn_dist = (bot.length / 2) + (stick_out / 2) + 3 #Can be changed!
        spawn_x = bot.x + spawn_dist * math.cos(rad)
        spawn_y = bot.y + spawn_dist * math.sin(rad)

        # Scoring from the front: if the piece would land in a goal that
        # accepts front scoring, it goes into the stack, same as the back
        # outtake does for the goals that accept that
        goal = goal_at(spawn_x, spawn_y)
        if goal is not None and goal_score_from(goal) in ("front", "both"):
            place_in_goal(goal, bot.inventory.pop())
            if sim.settings.get("intake_control_mode") == "toggle":
                bot.intake_state = "off"
        else:
            s = bot.inventory.pop()

            s["stored"] = False
            s["x"] = spawn_x
            s["y"] = spawn_y
        
            #Re-position physics body
            b = s["body"]
            eject_speed = sim.settings.get("intake_rev_velocity") * SCALE
        
            b.position = (spawn_x * SCALE, spawn_y * SCALE)
            b.velocity = (bot.body.velocity.x + eject_speed * math.cos(rad),
                          bot.body.velocity.y + eject_speed * math.sin(rad))
        
            #Re-add body & shape to space
            space.add(b)
            if "pymunk_shape" in s:
                space.add(s["pymunk_shape"])
                
            if sim.settings.get("intake_control_mode") == "toggle":
                bot.intake_state = "off"

    elif bot.has_outtake and bot.outtake_state == "out" and len(bot.inventory) > 0:
        cur_item = bot.inventory[0]
        if cur_item.get("travel_timer", 0.0) <= 0.0:
            rad = math.radians(bot.angle)
            
            stick_out_out = max(0.0, bot.outtake_length - bot.outtake_offset)
            spawn_dist = (bot.length / 2) + (stick_out_out / 2) + 3.0
            
            spawn_x = bot.x - spawn_dist * math.cos(rad) #Opposite side
            spawn_y = bot.y - spawn_dist * math.sin(rad)

            # Scoring: if the piece would land inside a goal, it goes into
            # that goal's stack instead of rolling out onto the floor
            goal = goal_at(spawn_x, spawn_y)
            if goal is not None and goal_score_from(goal) in ("back", "both"):
                place_in_goal(goal, bot.inventory.pop(0))
                if sim.settings.get("outtake_control_mode", "toggle") == "toggle":
                    bot.outtake_state = "off"
            else:
                s = bot.inventory.pop(0)

                s["stored"] = False
                s["x"] = spawn_x
                s["y"] = spawn_y
            
                # Re-position physics body
                b = s["body"]
                eject_speed = sim.settings.get("outtake_velocity", 15.0) * SCALE
            
                b.position = (spawn_x * SCALE, spawn_y * SCALE)
                # Apply ejection speed in the backward/opposite direction
                b.velocity = (bot.body.velocity.x - eject_speed * math.cos(rad),
                            bot.body.velocity.y - eject_speed * math.sin(rad))
            
                # Re-add body to PyMunk space
                space.add(b)
                if "pymunk_shape" in s:
                    space.add(s["pymunk_shape"])
                
                # Reset state if in toggle mode
                if sim.settings.get("outtake_control_mode", "toggle") == "toggle":
                    bot.outtake_state = "off"

    #Updating blocker steering. Once the match is over the Blocker stops dead,
    #same as the player's robot, so it can't keep pushing after the buzzer
    if match_phase == "over":
        if blocker.enabled:
            blocker.body.velocity = (0, 0)
            blocker.body.angular_velocity = 0
    else:
        blocker.update(bot, dt)
        
    #Divide the calculated movement into small chunks to prevent clipping into walls at high speed
    for _ in range(10):
        space.step(dt/10.0)
    #Translate backend position back to normal inches for frontend code
    bot.x = bot.body.position.x / SCALE
    bot.y = bot.body.position.y / SCALE
    bot.angle = math.degrees(bot.body.angle)
    bot.update_performance_stats(dt)
    bot.update_breadcrumb_trail()

    blocker.sync_from_physics() #Syncing the blocker's cords

    for item in bot.inventory:
        if item.get("travel_timer", 0.0) > 0.0:
            item["travel_timer"] = max(0.0, item["travel_timer"] - dt)

    #Making every shape that has "dynamic" and a backend "body" to follow/teleport to its invisible body location
    #Do this every tick so create visually smooth movement for user
    for s in sim.shapes:
        if s.get("body_type") == "dynamic" and "body" in s:
            b = s["body"]
            #Overriding the shape's location with the body's location
            if s["type"] == "rect":
                s["x"] = (b.position.x / SCALE) - (s["w"] / 2)
                s["y"] = (b.position.y / SCALE) - (s["h"] / 2)
                s["angle"] = math.degrees(b.angle)
            elif s["type"] == "circ":
                s["x"] = b.position.x / SCALE
                s["y"] = b.position.y / SCALE  
                s["angle"] = math.degrees(b.angle)
    
def loader_supply(loader):
    # How many pieces a loader starts a match with. Stored in the shape's
    # "mass" so loaders save and share without a format change.
    return max(0, int(round(loader.get("mass", 0))))

ALLIANCE_COLORS = {"red": (255, 80, 80), "blue": (80, 80, 255)}

def robot_touches_zone(zone, rx, ry, reach):
    # True if a robot centered at (rx, ry) comes within `reach` inches of a
    # rectangular zone, turned the way the zone is turned
    cx, cy = zone["x"] + zone["w"] / 2, zone["y"] + zone["h"] / 2
    a = math.radians(zone.get("angle", 0.0))
    dx, dy = rx - cx, ry - cy
    lx = dx * math.cos(a) + dy * math.sin(a)
    ly = -dx * math.sin(a) + dy * math.cos(a)
    ox = max(abs(lx) - zone["w"] / 2, 0.0)
    oy = max(abs(ly) - zone["h"] / 2, 0.0)
    return math.hypot(ox, oy) <= reach

def nearest_toggle(cx, cy):
    toggles = [t for t in sim.shapes if t.get("body_type") == "toggle"]
    if not toggles:
        return None
    return min(toggles, key=lambda t: math.hypot(t["x"] + t["w"] / 2 - cx, t["y"] + t["h"] / 2 - cy))

def goal_side(goal):
    # "red" / "blue" / None: the color of the goal. A goal is a colored base
    # with a plain zone on top, so the color is looked for on the zone first
    # and then on whatever sits under it at the same center.
    cx, cy = goal["x"] + goal["w"] / 2, goal["y"] + goal["h"] / 2
    for s in [goal] + [o for o in sim.shapes if o is not goal and o.get("type") == "rect"
                       and o.get("body_type") not in ("goal", "toggle", "loader")
                       and abs(o["x"] + o["w"] / 2 - cx) < 1 and abs(o["y"] + o["h"] / 2 - cy) < 1]:
        for name, c in ALLIANCE_COLORS.items():
            if tuple(s["color"]) == c:
                return name
    return None

def toggle_side(toggle):
    # The quadrant's color: "red" or "blue" if the goals that belong to this
    # toggle (the ones it is nearest to) include a red or blue goal, else None.
    # The center goal belongs to nobody.
    votes = {"red": 0, "blue": 0}
    for g in sim.shapes:
        if g.get("body_type") != "goal":
            continue
        cx, cy = g["x"] + g["w"] / 2, g["y"] + g["h"] / 2
        if in_midfield(cx, cy) or nearest_toggle(cx, cy) is not toggle:
            continue
        side = goal_side(g)
        if side:
            votes[side] += 1
    if votes["red"] == votes["blue"]:
        return None
    return "red" if votes["red"] > votes["blue"] else "blue"

def toggle_cycle(toggle):
    # The three colors a toggle turns through, in order. It starts at yellow,
    # and the quadrant's own color is always the second turn away: a blue
    # quadrant goes yellow, red, blue and a red one goes yellow, blue, red.
    # With no red or blue goal to go by, it uses yellow, red, blue.
    y, r, b = SCORE_YELLOW, ALLIANCE_COLORS["red"], ALLIANCE_COLORS["blue"]
    return [y, b, r] if toggle_side(toggle) == "red" else [y, r, b]

def update_toggles():
    # Each time a robot drives onto a toggle it turns one step around that
    # toggle's color cycle. Staying on it doesn't turn it again, you have to
    # leave and come back. If both robots are on it nobody turns it. "touched"
    # is remembered so scoring can ignore a toggle someone is still holding.
    for t in sim.shapes:
        if t.get("body_type") != "toggle":
            continue
        user_on = robot_touches_zone(t, bot.x, bot.y, bot.track_width / 2)
        blocker_on = blocker.enabled and robot_touches_zone(t, blocker.x, blocker.y, blocker.track_width / 2)
        was_user, was_blocker = t.get("tprev", (False, False))
        t["tprev"] = (user_on, blocker_on)
        t["touched"] = user_on or blocker_on
        arrived = (user_on and not was_user) or (blocker_on and not was_blocker)
        if arrived and not (user_on and blocker_on):
            cycle = toggle_cycle(t)
            now = tuple(t.get("tstate", t["color"]))
            step = cycle.index(now) if now in cycle else 0   # a color off the cycle counts as yellow
            t["tstate"] = cycle[(step + 1) % len(cycle)]

LOADER_REACH_IN = 36      # how close the robot has to be to a loader's center to be fed by it
LOADER_PIECE_RADIUS = 3.5   # only used when the field gives no other hint about piece size
_last_scored_radius = None  # size of the last piece that went into a goal

def piece_radius():
    # New pieces (from a loader, or taken back out of a goal) should be the
    # same size as the field's own pieces. Override pins are about 3.2 in
    # across, the older blocks are 7 in, and the loader shouldn't hand out
    # the wrong one. The size comes from the pieces lying on the field right
    # now. Once they have all been scored there is nothing left to look at,
    # so the size of the last piece that went into a goal is used instead.
    global _last_scored_radius
    radii = sorted(s["radius"] for s in sim.shapes
                   if s["type"] == "circ" and s.get("body_type") == "dynamic"
                   and not s.get("stored", False)
                   and tuple(s["color"]) in (SCORE_RED, SCORE_BLUE, SCORE_YELLOW))
    if radii:
        _last_scored_radius = None   # live pieces are the better guide
        return radii[len(radii) // 2]
    return _last_scored_radius or LOADER_PIECE_RADIUS

def load_piece():
    # The human player drops one piece onto the nearest loader the robot is
    # parked close to. The piece takes the loader's color and uses up one of
    # its supply. Start Match refills every loader.
    loaders = [g for g in sim.shapes if g.get("body_type") == "loader"]
    near = []
    for g in loaders:
        cx, cy = g["x"] + g["w"] / 2, g["y"] + g["h"] / 2
        d = math.hypot(bot.x - cx, bot.y - cy)
        if d <= LOADER_REACH_IN:
            near.append((d, g, cx, cy))
    if not near:
        show_toast("Park the robot next to a loader first" if loaders else "This field has no loader")
        return
    d, g, cx, cy = min(near, key=lambda t: t[0])
    left = g.get("left", loader_supply(g))
    if left <= 0:
        show_toast("That loader is empty")
        return
    # One piece at a time: a second one dropped on top of the first would
    # make the physics shove them apart hard
    for s in sim.shapes:
        if s.get("body_type") == "dynamic" and not s.get("stored", False):
            if math.hypot(s["x"] - cx, s["y"] - cy) < piece_radius() * 2:
                show_toast("Take the piece out of the loader first")
                return
    g["left"] = left - 1
    spawn_piece(cx, cy, g["color"])

def spawn_piece(x, y, color):
    # A new loose piece with its own physics body. Only this one body is
    # added, so pieces already rolling around aren't disturbed.
    piece = {"type": "circ", "x": x, "y": y, "radius": piece_radius(), "angle": 0.0,
             "color": tuple(color), "body_type": "dynamic", "mass": 1.0,
             "friction": 0.5, "elasticity": 0.0, "is_overpass": False}
    sim.shapes.append(piece)
    rad_px = piece["radius"] * SCALE
    body = pymunk.Body(piece["mass"], pymunk.moment_for_circle(piece["mass"], 0, rad_px), body_type=pymunk.Body.DYNAMIC)
    body.position = (x * SCALE, y * SCALE)
    shape = pymunk.Circle(body, rad_px)
    shape.friction = piece["friction"]
    shape.elasticity = piece["elasticity"]
    space.add(body, shape)
    piece["body"] = body
    return piece

# Descoring: running the intake in over a goal takes its top piece back out,
# one every half second. Only goals the front can score into allow it - if
# the front can put pieces in, it can take them out.
DESCORE_INTERVAL_S = 0.5
descore_cooldown = 0.0

def descore_from(goal):
    global descore_cooldown
    stack = tuple(goal.get("stack", ()))
    piece = spawn_piece(goal["x"] + goal["w"] / 2, goal["y"] + goal["h"] / 2, stack[-1])
    goal["stack"] = stack[:-1]
    # Straight into the robot's bag, the same way picking one up does
    space.remove(piece["body"])
    for shape_ref in list(space.shapes):
        if shape_ref.body == piece["body"]:
            space.remove(shape_ref)
            piece["pymunk_shape"] = shape_ref
    piece["stored"] = True
    piece["travel_timer"] = bot.timer_delay if bot.delay_flag else 0.0
    bot.inventory.append(piece)
    descore_cooldown = DESCORE_INTERVAL_S

def goal_at(x, y):
    # The goal zone (if any) that covers a field point, in inches. Goals can
    # be rotated, so the point is turned back into the goal's own frame.
    for g in sim.shapes:
        if g.get("body_type") != "goal":
            continue
        cx, cy = g["x"] + g["w"] / 2, g["y"] + g["h"] / 2
        a = math.radians(g.get("angle", 0.0))
        dx, dy = x - cx, y - cy
        lx = dx * math.cos(a) + dy * math.sin(a)
        ly = -dx * math.sin(a) + dy * math.cos(a)
        if abs(lx) <= g["w"] / 2 and abs(ly) <= g["h"] / 2:
            return g
    return None

def place_in_goal(goal, piece):
    # The piece leaves the field for good and its color joins the goal's
    # stack. The stack is a tuple that gets replaced, never edited, so
    # copies of the goal (duplicate, undo) can't end up sharing one list.
    goal["stack"] = tuple(goal.get("stack", ())) + (tuple(piece["color"]),)
    global _last_scored_radius
    _last_scored_radius = piece["radius"]
    for i, sh in enumerate(sim.shapes):
        if sh is piece:
            sim.shapes.pop(i)
            break

def create_field_boundaries():
    #Example: Segment(body type, starting point, end point, thickness)
    left_wall = pymunk.Segment(space.static_body, (0,0), (0,FIELD_PIXELS), 5)
    right_wall = pymunk.Segment(space.static_body, (FIELD_PIXELS,0), (FIELD_PIXELS,FIELD_PIXELS), 5)
    #For PyMunk, the origin (0,0) is bottom left rather than top left like Pygame - Remember it!
    top_wall = pymunk.Segment(space.static_body, (0,FIELD_PIXELS), (FIELD_PIXELS,FIELD_PIXELS), 5)
    bottom_wall = pymunk.Segment(space.static_body, (0,0), (FIELD_PIXELS, 0), 5)

    for wall in [left_wall, right_wall, top_wall, bottom_wall]:
        wall.friction = 0.5 #Ability to change to whatever, depending on the user's needs
        wall.elasticity = 1.0
        space.add(wall)

#The initial "setup" function reads UI shapes and user inputs (Static or Dynamic) and creates corresponding PyMunk bodies with mass, friction, etc.
def sync_custom_obstacles_to_physics():
    #Not allowing for stack-ups
    for body in list(space.bodies):
        # blocker.body/shape need the same protection bot.body/shape already
        # get - without this, they get silently removed here on every mode
        # switch, but blocker._added_to_space never finds out, so the
        # blocker thinks it's still properly in the physics world when it's
        # actually detached (the "ghost object" bug)
        if body != bot.body and body != space.static_body and not (blocker._added_to_space and body == blocker.body):
            space.remove(body)

    for shape in list(space.shapes):
        if shape != bot.shape and not (blocker._added_to_space and shape == blocker.shape):
            # Keep field boundary segments safe
            if isinstance(shape, pymunk.Segment): continue
            space.remove(shape)

    #Looping through UI shapes and spawning them to the PyMunk backend
    for s in sim.shapes:
        b_type = s.get("body_type", "static")
        fric_val = s.get("friction", 0.5)
        elas_val = s.get("elasticity", 0.0)
        if b_type == "static":
            # Static: Can't be moved
            if s["type"] == "rect":
                body = space.static_body
                # Calculate center and dimensions (pixel scale)
                cx = (s["x"] + s["w"]/2) * SCALE
                cy = (s["y"] + s["h"]/2) * SCALE
                box_shape = pymunk.Poly.create_box(body, (s["w"] * SCALE, s["h"] * SCALE))
                box_shape.unsafe_set_vertices([
                    pymunk.Vec2d(v.x + cx, v.y + cy) for v in box_shape.get_vertices()
                ])
                box_shape.friction = fric_val
                box_shape.elasticity = elas_val
                space.add(box_shape)

            elif s["type"] == "circ":
                body = space.static_body
                cx = s["x"] * SCALE
                cy = s["y"] * SCALE
                circ_shape = pymunk.Circle(body, s["radius"] * SCALE, (cx, cy))
                circ_shape.friction = fric_val
                circ_shape.elasticity = elas_val
                space.add(circ_shape)
            
        elif b_type == "dynamic":
            # Dynamic: Movable objects on the field
            #Read mass from shape dictionary, default to 1.0 if none
            mass = s.get("mass", 1.0) # Weight in arbitrary physics units
            
            if s["type"] == "rect":
                w_px, h_px = s["w"] * SCALE, s["h"] * SCALE
                moment = pymunk.moment_for_box(mass, (w_px, h_px)) #Calculate moment of inertia (rotational resistance) based on shape)
                body = pymunk.Body(mass, moment, body_type=pymunk.Body.DYNAMIC) #Creating a body with the given attributes
                body.position = ((s["x"] + s["w"]/2) * SCALE, (s["y"] + s["h"]/2) * SCALE) 
                body.angle = math.radians(s.get("angle", 0.0))
                
                shape = pymunk.Poly.create_box(body, (w_px, h_px))
                shape.friction = fric_val
                shape.elasticity = elas_val
                space.add(body, shape)
                s["body"] = body #Stores a reference to the backend body (aka this specific shape has this body)

            elif s["type"] == "circ":
                rad_px = s["radius"] * SCALE
                moment = pymunk.moment_for_circle(mass, 0, rad_px)
                body = pymunk.Body(mass, moment, body_type=pymunk.Body.DYNAMIC)
                body.position = (s["x"] * SCALE, s["y"] * SCALE)
                
                shape = pymunk.Circle(body, rad_px)
                shape.friction = fric_val
                shape.elasticity = elas_val
                space.add(body, shape)
                s["body"] = body #Stores a reference to the backend body (aka this specific shape has this body)

            # A piece the robot is carrying has to stay out of the world, the
            # same way picking it up took it out. Without this, switching
            # modes dropped an invisible copy of it back on the field.
            if s.get("stored", False) and "body" in s:
                space.remove(s["body"], shape)
                s["pymunk_shape"] = shape
# =====================================================================
# 5. GRAPHICS & UI DRAWING SYSTEM
# =====================================================================
screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
pygame.display.set_caption("VEX Simulator - Clean Architecture")
clock = pygame.time.Clock()

# Load Field Graphics safely
try:
    raw_field = pygame.image.load("field.png").convert()
    field_img = pygame.transform.rotate(raw_field, -90)
    field_img = pygame.transform.scale(field_img, (FIELD_PIXELS, FIELD_PIXELS))
except:
    field_img = pygame.Surface((FIELD_PIXELS, FIELD_PIXELS))
    field_img.fill(DARK)
    # The field picture isn't included in the download, so "image" would just
    # be a blank dark screen. Use the grid field instead.
    if sim.settings.get("field_source") == "image":
        sim.settings["field_source"] = "custom"

# Property inputs panel definitions
shape_panel_y = 255

COLOR_PALETTE = [(150,150,150), (255,80,80), (80,80,255), (255,220,0), (80,200,120)]
color_button_rects = [pygame.Rect(FIELD_PIXELS + 20 + i*36, shape_panel_y + 180, 30, 30) for i in range(len(COLOR_PALETTE))]

#Pause Menu Modal (pop-up) definitions
MODAL_W, MODAL_H = 280, 350 #Width and Height of modal
modal_x = (WINDOW_WIDTH - MODAL_W) // 2 #Top-left of the modal
modal_y = (WINDOW_HEIGHT - MODAL_H) // 2

pause_modal_rect = pygame.Rect(modal_x, modal_y, MODAL_W, MODAL_H)

#Global buttons - ui.py
def set_mode_drive():
    sim.current_mode = "drive"
    sim.selected_shape_idx = None
    sim.multi_selected = []
    sim.active_textbox = None
    bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green"))
    sync_custom_obstacles_to_physics()
    remember_match_field()

def set_mode_edit():
    sim.current_mode = "edit"
    sim.current_page = "edit 1"
    # A flipped toggle goes back to the color chosen in the editor, so the
    # color picked there is the one that shows while editing
    for sh in sim.shapes:
        sh.pop("tstate", None)
        sh.pop("touched", None)
        sh.pop("tprev", None)

def toggle_page():
    if sim.current_mode == "studio":
        sim.current_page = "studio 2" if sim.current_page == "studio 1" else "studio 1"
    elif sim.current_mode == "edit":
        sim.current_page = "edit 2" if sim.current_page == "edit 1" else "edit 1"

btn_mode_drive = UIButton(FIELD_PIXELS + 20, 20, 120, 30, "Drive", action_callback=set_mode_drive)
btn_mode_edit = UIButton(FIELD_PIXELS + 160, 20, 120, 30, "Edit", action_callback=set_mode_edit)
btn_page_switch = UIButton(FIELD_PIXELS + 280, 810, 50, 35, "Next", action_callback=toggle_page)

global_nav_ui = [btn_mode_drive, btn_mode_edit, btn_page_switch]

# Slider and Dropdown - ui.py
def update_speed(new_val):
    sim.settings["speed_scale"] = new_val
    save_settings()
def update_turn(new_val):
    sim.settings["turn_scale"] = new_val
    save_settings()
def update_add_shape(new_val):
    sim.add_shape_type = {"Rectangle": "rect", "Circle": "circ", "Goal": "goal", "Loader": "loader", "Toggle": "toggle"}[new_val]

speed_slider = UISlider(FIELD_PIXELS + 20, 170, 200, 6, "Robot's speed multiplier:", 0.3, 1.5, sim.settings.get("speed_scale", 1.0), update_speed)
turn_slider = UISlider(FIELD_PIXELS + 20, 210, 200, 6, "Robot's turn multiplier:", 0.3, 1.5, sim.settings.get("turn_scale", 1.0), update_turn)
shape_dropdown = UIDropdown(FIELD_PIXELS + 20, 175, 140, 24, ["Rectangle", "Circle", "Goal", "Loader", "Toggle"], 0, update_add_shape)

#Pause menu - ui.py
def action_resume(): sim.paused = False
def action_settings(): sim.paused_sub_menu = "settings"
def action_open_maps(): sim.paused_sub_menu = "maps"
def action_close_maps(): sim.paused_sub_menu = "main"
def action_open_controls(): sim.paused_sub_menu = "controls"
def action_exit(): pygame.quit(); raise SystemExit
def action_studio():
    if sim.current_mode == "studio":
        sim.current_mode = "drive"
        sim.selected_shape_idx = None
        sim.multi_selected = []
        sim.active_textbox = None
        bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green"))
        sync_custom_obstacles_to_physics()
    else:
        sim.current_mode = "studio"
        sim.current_page = "studio 1"
    sim.paused = False

btn_pause_resume = UIButton(modal_x + 30, modal_y + 60, 220, 36, "Resume Game", action_callback=action_resume)
btn_pause_resume.default_color = GREEN
btn_pause_studio = UIButton(modal_x + 30, modal_y + 105, 220, 36, "Robot Design Studio", action_callback=action_studio)
btn_pause_maps = UIButton(modal_x + 30, modal_y + 150, 220, 36, "Load Field", action_callback=action_open_maps)
btn_pause_controls = UIButton(modal_x + 30, modal_y + 195, 220, 36, "Controls", action_callback=action_open_controls)
btn_pause_settings = UIButton(modal_x + 30, modal_y + 240, 220, 36, "Settings & Keybinds", action_callback=action_settings)
btn_pause_exit = UIButton(modal_x + 30, modal_y + 285, 220, 36, "Exit Simulator", action_callback=action_exit)
btn_pause_exit.default_color = RED

# Rendering list to loop through in draw_everything()
pause_ui = [btn_pause_resume, btn_pause_studio, btn_pause_maps, btn_pause_controls, btn_pause_settings, btn_pause_exit]

# Load Field screen - one button per field (built-in first, then the User's
# saved ones) with a one-line description under it, then the + button that
# saves the current field, then Back. Rebuilt whenever the list changes.
MAP_ROW_H = 62
MAP_VISIBLE_ROWS = 6      # the list is a fixed size: this many rows show, the rest scroll
maps_tab = "practice"     # which page of Load Field is showing: "practice" (built in) or "custom" (the user's)
maps_modal_rect = pygame.Rect(0, 0, 440, 300)
maps_ui = []              # the buttons that stay put under the list (Save, Import, Back)
maps_list = ScrollView(0, 0, 400, 300)

class UILabel(UIElement):
    # Plain text that lives inside a ScrollView, so a field's description
    # scrolls together with its row instead of staying behind.
    def __init__(self, x, y, w, h, text, color=LIGHT_GRAY):
        super().__init__(x, y, w, h)
        self.text, self.color = text, color
    def draw(self, surface):
        if self.text:
            draw_small(self.text, self.screen_rect.x, self.screen_rect.y, self.color)

def scroll_maps_to_bottom():
    maps_list.scroll_y = -maps_list.max_scroll

def set_maps_tab(tab):
    global maps_tab
    maps_tab = tab
    maps_list.scroll_y = 0       # each page starts at its top
    rebuild_maps_ui()

def show_custom_tab_bottom():
    # After saving or importing: jump to the Custom page, last row, so the
    # new field is the one in view
    global maps_tab
    maps_tab = "custom"
    rebuild_maps_ui()
    scroll_maps_to_bottom()

def rebuild_maps_ui():
    global maps_modal_rect, maps_ui, maps_list
    on_custom = maps_tab == "custom"
    entries = saved_fields if on_custom else PRACTICE_MAPS
    view_h = MAP_VISIBLE_ROWS * MAP_ROW_H + 8
    list_top = 94                              # title, then the two tabs, then the list
    bottom_h = 14 + 36 + 14 + 36 + 20          # gap, Save/Import row, gap, Back, margin
    maps_modal_rect = pygame.Rect(0, 0, 440, list_top + view_h + bottom_h)
    maps_modal_rect.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
    x0, y0 = maps_modal_rect.x + 30, maps_modal_rect.y

    old_scroll = maps_list.scroll_y
    maps_list = ScrollView(maps_modal_rect.x + 20, y0 + list_top, 400, view_h)
    for i, e in enumerate(entries):
        row_y = 8 + i * MAP_ROW_H           # positions inside the list, not the window
        is_saved = on_custom
        # Saved fields get Share, Edit (rename) and a small red X on the
        # right, so the name button is shorter to make room. Built-in maps
        # can't be renamed or deleted.
        maps_list.add_child(UIButton(10, row_y, 214 if is_saved else 380, 36, e["name"],
                                     action_callback=lambda m=e: ask_load_field_entry(m)))
        if is_saved:
            maps_list.add_child(UIButton(230, row_y, 60, 36, "Share",
                                         action_callback=lambda m=e: start_share(m)))
            maps_list.add_child(UIButton(296, row_y, 54, 36, "Edit",
                                         action_callback=lambda m=e: start_rename(m)))
            btn_x = UIButton(356, row_y, 34, 36, "X",
                             action_callback=lambda m=e: ask_delete_saved_field(m))
            btn_x.default_color = RED
            maps_list.add_child(btn_x)
        maps_list.add_child(UILabel(12, row_y + 40, 376, 16, entry_blurb(e)))
    if on_custom and not entries:
        for k, line in enumerate(("No saved fields yet.", "",
                                  "+ Save current keeps the field you're on,",
                                  "Import code adds one from a friend.")):
            maps_list.add_child(UILabel(12, 30 + k * 20, 376, 16, line))
    maps_list.add_child(UILabel(0, 8 + len(entries) * MAP_ROW_H, 1, 1, ""))   # breathing room under the last row
    maps_list.scroll_speed = MAP_ROW_H // 2
    maps_list.scroll_y = max(-maps_list.max_scroll, min(0, old_scroll))   # keep the place after a rename or delete

    plus_y = list_top + view_h + 14
    # The active page's tab is green, same as the other pick-one buttons
    tab_practice = UIButton(x0, y0 + 52, 185, 30, f"Practice ({len(PRACTICE_MAPS)})",
                            action_callback=lambda: set_maps_tab("practice"))
    tab_custom = UIButton(x0 + 195, y0 + 52, 185, 30, f"Custom ({len(saved_fields)}/{MAX_SAVED_FIELDS})",
                          action_callback=lambda: set_maps_tab("custom"))
    tab_practice.default_color = LIGHT_GRAY if on_custom else GREEN
    tab_custom.default_color = GREEN if on_custom else LIGHT_GRAY
    btn_plus = UIButton(x0, y0 + plus_y, 185, 36, "+ Save current", action_callback=action_save_current_field)
    btn_plus.default_color = GREEN
    maps_ui = [tab_practice, tab_custom, btn_plus,
               UIButton(x0 + 195, y0 + plus_y, 185, 36, "Import code", action_callback=start_import),
               UIButton(x0, y0 + plus_y + 50, 380, 36, "Back to Pause Menu", action_callback=action_close_maps)]

def draw_list_scrollbar(v):
    # A thin bar on the right edge of a ScrollView, only when there's more to scroll to
    if v.max_scroll <= 0:
        return
    track = pygame.Rect(v.screen_rect.right - 9, v.screen_rect.y + 10, 4, v.screen_rect.h - 20)
    pygame.draw.rect(screen, (55, 55, 65), track, border_radius=2)
    thumb_h = max(24, int(track.h * v.screen_rect.h / (v.screen_rect.h + v.max_scroll)))
    thumb_y = track.y + int((track.h - thumb_h) * (-v.scroll_y / v.max_scroll))
    pygame.draw.rect(screen, (150, 150, 160), pygame.Rect(track.x, thumb_y, 4, thumb_h), border_radius=2)

load_saved_fields_file()
rebuild_maps_ui()

#===Settings & Keybinds page===
# Same look as Load Field: a title, a fixed-size scrolling list, and the
# buttons that matter (Reset, Back) pinned underneath so they never scroll away.
# The rows come from the KEYBIND_PAGE table, so adding a bindable action is
# one line there.
KEYBIND_PAGE = [
    ("MATCH LOADS", [
        ("load_piece", "Load a piece"),
    ]),
    ("DRIVING (ARCADE AND CUSTOM)", [
        ("arcade_fwd", "Forward"),
        ("arcade_back", "Backward"),
        ("arcade_left", "Turn left"),
        ("arcade_right", "Turn right"),
    ]),
    ("DRIVING (TANK)", [
        ("tank_left_fwd", "Left side forward"),
        ("tank_left_back", "Left side back"),
        ("tank_right_fwd", "Right side forward"),
        ("tank_right_back", "Right side back"),
    ]),
    ("INTAKE AND OUTTAKE", [
        ("intake_in", "Intake in"),
        ("intake_out", "Intake out"),
        ("outtake_score", "Outtake score"),
    ]),
]
# Keys that already mean something and can't be given to an action
FIXED_KEYS = {
    pygame.K_ESCAPE: "pausing",
    pygame.K_v: "the Blocker debug view",
    pygame.K_n: "the Blocker navigation mode",
}
SETTINGS_ROW_H = 48
SETTINGS_VISIBLE_H = 6 * SETTINGS_ROW_H
# Two columns of buttons, Keyboard then Controller, with their titles pinned
# above the list so they stay put while the rows scroll.
SETTINGS_W = 640
SETTINGS_LIST_TOP = 86
SETTINGS_KEY_X, SETTINGS_PAD_X, SETTINGS_COL_W = 216, 396, 170

def key_label(k):
    return pygame.key.name(k).upper() or f"KEY {k}"

def action_name(action):
    for _title, rows in KEYBIND_PAGE:
        for a, label in rows:
            if a == action:
                return label
    return action

# What each stick does, shown (greyed, not clickable) in the Controller column
# because a stick can't be given a new job by pressing a button.
STICK_LABELS = {
    "arcade_fwd": "Left stick up", "arcade_back": "Left stick down",
    "arcade_left": "Right stick left", "arcade_right": "Right stick right",
    "tank_left_fwd": "Left stick up", "tank_left_back": "Left stick down",
    "tank_right_fwd": "Right stick up", "tank_right_back": "Right stick down",
}
# Button names for the V5 Controller's numbering (see the GAMEPAD table)
GAMEPAD_BUTTON_NAMES = {0: "B", 1: "A", 2: "Y", 3: "X", 4: "L1", 5: "R1", 6: "L2", 7: "R2",
                        12: "Arrow up", 13: "Arrow down", 14: "Arrow left", 15: "Arrow right"}

def gamepad_button_label(b):
    return GAMEPAD_BUTTON_NAMES.get(b, f"Button {b}")

def start_remap(action):
    sim.remapping_pad = None
    sim.remapping_key = action

def start_remap_pad(action):
    # Needs the controller to be plugged in, otherwise nothing could answer
    if joystick is None:
        show_toast("Plug in a controller first")
        return
    sim.remapping_key = None
    sim.remapping_pad = action

def try_rebind_pad(button):
    # Same rule as keys: a button that already does something is refused with
    # a message, and the page keeps waiting for another one.
    action = sim.remapping_pad
    for other in GAMEPAD_BUTTON_ACTIONS:
        if other != action and GAMEPAD[other] == button:
            show_toast(f"{gamepad_button_label(button)} is already {action_name(other)}")
            return False
    GAMEPAD[action] = button
    sim.remapping_pad = None
    save_settings()
    return True

def try_rebind(key):
    # Returns True if the key was taken. A key that already does something
    # is refused with a message, and the page keeps waiting for another one.
    action = sim.remapping_key
    if key in FIXED_KEYS:
        show_toast(f"{key_label(key)} is already used for {FIXED_KEYS[key]}")
        return False
    for other, k in sim.settings["keybinds"].items():
        if other != action and k == key:
            show_toast(f"{key_label(key)} is already {action_name(other)}")
            return False
    sim.settings["keybinds"][action] = key
    sim.remapping_key = None
    save_settings()
    return True

def toggle_alliance():
    sim.settings["alliance"] = "blue" if sim.settings.get("alliance", "red") == "red" else "red"
    save_settings()

def toggle_slew():
    sim.settings["slew"] = not sim.settings.get("slew", True)
    save_settings()

def toggle_drive_curve():
    sim.settings["drive_curve"] = "cubic" if sim.settings.get("drive_curve") != "cubic" else "linear"
    save_settings()

def toggle_mode():
    sim.settings["intake_control_mode"] = "hold" if sim.settings["intake_control_mode"] == "toggle" else "toggle"
    save_settings()

def reset_keybinds():
    sim.settings["keybinds"] = dict(DEFAULT_KEYBINDS)
    GAMEPAD.update(DEFAULT_GAMEPAD_BUTTONS)
    sim.remapping_key = None
    sim.remapping_pad = None
    save_settings()

def close_settings():
    sim.remapping_key = None
    sim.remapping_pad = None
    sim.paused_sub_menu = "main"

settings_modal_rect = pygame.Rect(0, 0, SETTINGS_W, SETTINGS_LIST_TOP + SETTINGS_VISIBLE_H + 8 + 14 + 36 + 10 + 36 + 20)
settings_modal_rect.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
settings_list = ScrollView(settings_modal_rect.x + 20, settings_modal_rect.y + SETTINGS_LIST_TOP, SETTINGS_W - 40, SETTINGS_VISIBLE_H + 8)
settings_key_buttons = {}     # action name -> its button, so the draw code can show the current key
settings_pad_buttons = {}     # same for the Controller column (only the four button actions)
settings_dynamic_labels = []  # (label, function giving its text) pairs refreshed every frame

def build_settings_page():
    y = 8
    for title, rows in KEYBIND_PAGE:
        settings_list.add_child(UILabel(14, y + 6, 380, 16, title, (140, 200, 255)))
        y += 30
        for action, label in rows:
            settings_list.add_child(UILabel(14, y + 11, 200, 16, label, WHITE))
            btn = UIButton(SETTINGS_KEY_X, y, SETTINGS_COL_W, 36, "", action_callback=lambda a=action: start_remap(a))
            settings_key_buttons[action] = btn
            settings_list.add_child(btn)
            if action in GAMEPAD_BUTTON_ACTIONS:
                pad_btn = UIButton(SETTINGS_PAD_X, y, SETTINGS_COL_W, 36, "", action_callback=lambda a=action: start_remap_pad(a))
                settings_pad_buttons[action] = pad_btn
            else:
                # A stick: shown flat and grey so it reads as "fixed", not a button
                flat = (58, 58, 68)
                pad_btn = UIButton(SETTINGS_PAD_X, y, SETTINGS_COL_W, 36, STICK_LABELS[action],
                                   default_color=flat, hover_color=flat, text_color=LIGHT_GRAY)
            settings_list.add_child(pad_btn)
            y += SETTINGS_ROW_H
        y += 6
    # How the intake and outtake keys act
    settings_list.add_child(UILabel(14, y + 6, 380, 16, "KEY AND BUTTON BEHAVIOR", (140, 200, 255)))
    y += 30
    settings_list.add_child(UILabel(14, y + 11, 200, 16, "Intake mode", WHITE))
    settings_mode_btn = UIButton(SETTINGS_KEY_X, y, SETTINGS_PAD_X + SETTINGS_COL_W - SETTINGS_KEY_X, 36, "", action_callback=toggle_mode)
    settings_list.add_child(settings_mode_btn)
    y += SETTINGS_ROW_H - 6
    hint = UILabel(14, y, 560, 16, "", LIGHT_GRAY)
    settings_list.add_child(hint)
    y += 30
    # Which side the user's robot plays for - decides its color and the side the Blocker plays
    settings_list.add_child(UILabel(14, y + 6, 380, 16, "MATCH", (140, 200, 255)))
    y += 30
    settings_list.add_child(UILabel(14, y + 11, 200, 16, "Your alliance", WHITE))
    global settings_alliance_btn
    settings_alliance_btn = UIButton(SETTINGS_KEY_X, y, SETTINGS_PAD_X + SETTINGS_COL_W - SETTINGS_KEY_X, 36, "", action_callback=toggle_alliance)
    settings_list.add_child(settings_alliance_btn)
    y += SETTINGS_ROW_H
    # How fast the robot gets up to speed. Keys feel this most, since they are all or nothing.
    settings_list.add_child(UILabel(14, y + 6, 380, 16, "DRIVE FEEL", (140, 200, 255)))
    y += 30
    settings_list.add_child(UILabel(14, y + 11, 200, 16, "Acceleration", WHITE))
    global settings_slew_btn, settings_slew_hint
    settings_slew_btn = UIButton(SETTINGS_KEY_X, y, SETTINGS_PAD_X + SETTINGS_COL_W - SETTINGS_KEY_X, 36, "", action_callback=toggle_slew)
    settings_list.add_child(settings_slew_btn)
    y += SETTINGS_ROW_H - 6
    settings_slew_hint = UILabel(14, y, 560, 16, "", LIGHT_GRAY)
    settings_list.add_child(settings_slew_hint)
    y += 30
    # How a stick push turns into power. Only the controller has this, keys are all or nothing.
    settings_list.add_child(UILabel(14, y + 6, 380, 16, "CONTROLLER STICKS", (140, 200, 255)))
    y += 30
    settings_list.add_child(UILabel(14, y + 11, 200, 16, "Drive curve", WHITE))
    global settings_curve_btn, settings_curve_hint
    settings_curve_btn = UIButton(SETTINGS_KEY_X, y, SETTINGS_PAD_X + SETTINGS_COL_W - SETTINGS_KEY_X, 36, "", action_callback=toggle_drive_curve)
    settings_list.add_child(settings_curve_btn)
    y += SETTINGS_ROW_H - 6
    settings_curve_hint = UILabel(14, y, 560, 16, "", LIGHT_GRAY)
    settings_list.add_child(settings_curve_hint)
    y += 30
    settings_list.add_child(UILabel(0, y + 30, 1, 1, ""))   # breathing room at the bottom
    settings_list.scroll_speed = SETTINGS_ROW_H // 2
    return settings_mode_btn, hint

settings_mode_btn, settings_mode_hint = build_settings_page()
_sm_x = settings_modal_rect.x + 30
_sm_y = settings_modal_rect.y + SETTINGS_LIST_TOP + SETTINGS_VISIBLE_H + 8 + 14
settings_ui = [
    UIButton(_sm_x, _sm_y, SETTINGS_W - 60, 36, "Reset keys and buttons to defaults", action_callback=reset_keybinds),
    UIButton(_sm_x, _sm_y + 46, SETTINGS_W - 60, 36, "Back to Pause Menu", action_callback=close_settings),
]

def draw_settings_page():
    r = settings_modal_rect
    pygame.draw.rect(screen, (35, 35, 45), r, border_radius=12)
    pygame.draw.rect(screen, YELLOW, r, 2, border_radius=12)
    title = "SETTINGS & KEYBINDS"
    draw_text(title, r.centerx - FONT.size(title)[0] // 2, r.y + 20, YELLOW)
    for action, btn in settings_key_buttons.items():
        waiting = sim.remapping_key == action
        btn.text = "Press a key..." if waiting else key_label(sim.settings["keybinds"][action])
        btn.default_color = YELLOW if waiting else LIGHT_GRAY
    for action, btn in settings_pad_buttons.items():
        waiting = sim.remapping_pad == action
        btn.text = "Press a button..." if waiting else gamepad_button_label(GAMEPAD[action])
        btn.default_color = YELLOW if waiting else LIGHT_GRAY
    # Column titles, pinned above the list. The one you are using right now is
    # yellow, and a dot next to Controller shows if one is plugged in.
    using_pad = sim.settings["input_mode"] == "controller"
    list_x, head_y = settings_list.screen_rect.x, r.y + SETTINGS_LIST_TOP - 24
    for text, col_x, active in (("Keyboard", SETTINGS_KEY_X, not using_pad), ("Controller", SETTINGS_PAD_X, using_pad)):
        w = FONT.size(text)[0]
        draw_text(text, list_x + col_x + (SETTINGS_COL_W - w) // 2, head_y, YELLOW if active else LIGHT_GRAY)
    dot_x = list_x + SETTINGS_PAD_X + (SETTINGS_COL_W + FONT.size("Controller")[0]) // 2 + 12
    pygame.draw.circle(screen, (110, 220, 140) if joystick is not None else (190, 70, 70), (dot_x, head_y + FONT.get_height() // 2), 5)
    mode = sim.settings["intake_control_mode"]
    settings_mode_btn.text = mode.upper()
    red_side = sim.settings.get("alliance", "red") == "red"
    settings_alliance_btn.text = "RED" if red_side else "BLUE"
    settings_alliance_btn.default_color = (210, 90, 90) if red_side else (100, 100, 230)
    ramped = sim.settings.get("slew", True)
    settings_slew_btn.text = "RAMPED" if ramped else "INSTANT"
    settings_slew_hint.text = ("Eases up to full speed like the robot (0.25 s). Stopping is instant" if ramped
                               else "Full speed the moment you press. Not like the robot")
    cubic = sim.settings.get("drive_curve") == "cubic"
    settings_curve_btn.text = "CUBIC" if cubic else "LINEAR"
    settings_curve_hint.text = ("Gentler near center, the robot's cubic ramp" if cubic
                                else "1 to 1, how the robot drives now")
    settings_mode_hint.text = ("Press once to start, again to stop" if mode == "toggle"
                               else "Works only while the key or button is held down")
    settings_list.draw(screen)
    draw_list_scrollbar(settings_list)
    if sim.remapping_key is not None:
        msg = f"Press a key for '{action_name(sim.remapping_key)}'  (Esc cancels)"
        draw_small(msg, r.centerx - SMALL_FONT.size(msg)[0] // 2, r.y + 44, (110, 220, 140))
    elif sim.remapping_pad is not None:
        msg = f"Press a controller button for '{action_name(sim.remapping_pad)}'  (Esc cancels)"
        draw_small(msg, r.centerx - SMALL_FONT.size(msg)[0] // 2, r.y + 44, (110, 220, 140))
    for element in settings_ui:
        element.draw(screen)

# Controls screen - a plain cheat sheet of what each key and mouse action
# does, grouped by mode. The three intake keys are read from the saved
# keybinds so the sheet stays right after the user remaps them.
def controls_sections():
    kb = sim.settings["keybinds"]
    kn = lambda a: key_label(kb[a])
    k_in = pygame.key.name(kb["intake_in"]).upper()
    k_out = pygame.key.name(kb["intake_out"]).upper()
    k_score = pygame.key.name(kb["outtake_score"]).upper()
    return [
        ("DRIVE MODE", [
            (f"{kn('arcade_fwd')} / {kn('arcade_back')}", "Forward / back (Arcade and Custom)"),
            (f"{kn('arcade_left')} / {kn('arcade_right')}", "Turn left / right (Arcade and Custom)"),
            (f"{kn('tank_left_fwd')} / {kn('tank_left_back')}", "Left side forward / back (Tank)"),
            (f"{kn('tank_right_fwd')} / {kn('tank_right_back')}", "Right side forward / back (Tank)"),
            (f"{k_in} / {k_out}", "Intake in / out"),
            (k_score, "Outtake (score)"),
            (kn("load_piece"), "Feed a piece from the nearest loader"),
            ("V", "Cycle the Blocker's debug view"),
            ("N", "Switch the Blocker's navigation mode"),
        ]),
        ("EDIT MODE", [
            ("Click + drag", "Move a shape, the robot or the Blocker"),
            ("Drag empty field", "Draw a box to select many shapes"),
            ("White dot", "Drag to resize the selected shape"),
            ("Ring dot", "Drag to resize the Blocker's defend zone"),
            ("Ctrl+A", "Select all shapes"),
            ("Ctrl+D", "Duplicate the selection"),
            ("Arrow keys", "Nudge the selection 1 in (Shift: 6 in)"),
            ("R / Shift+R", "Rotate a group 15 degrees each way"),
            ("Backspace", "Delete the selection"),
            ("Ctrl+Z", "Undo"),
            ("Ctrl+Y / Ctrl+Shift+Z", "Redo"),
        ]),
        ("STUDIO MODE", [
            ("Pause > Studio", "Open Studio (same button goes back)"),
            ("Click a box", "Type a number, then Enter to apply it"),
            ("Next / Back", "Flip between the two Studio pages"),
            ("Page 1", "Size, wheels, gears, mass, motor"),
            ("Page 2", "Intake and outtake: on/off, size, capacity"),
        ]),
        ("EVERYWHERE", [
            ("Esc", "Open or close the pause menu"),
            ("Pause > Settings", "Change drive style, intake keys and more"),
        ]),
    ]

# The box is sized from what's in it, so adding a row never runs it off the
# window or leaves a big empty gap above the Back button.
_ctl_sections = controls_sections()
_ctl_h = 62 + sum(22 + 20 * len(rows) + 12 for _t, rows in _ctl_sections) + 64
controls_modal_rect = pygame.Rect(0, 0, 600, min(_ctl_h, WINDOW_HEIGHT - 20))
controls_modal_rect.center = (WINDOW_WIDTH // 2, WINDOW_HEIGHT // 2)
btn_controls_back = UIButton(controls_modal_rect.x + 30, controls_modal_rect.bottom - 56, 540, 36,
                             "Back to Pause Menu", action_callback=action_close_maps)

def draw_controls_screen():
    r = controls_modal_rect
    pygame.draw.rect(screen, (35, 35, 45), r, border_radius=12)
    pygame.draw.rect(screen, YELLOW, r, 2, border_radius=12)
    draw_text("CONTROLS", r.x + 225, r.y + 18, YELLOW)
    y = r.y + 62
    for title, rows in controls_sections():
        draw_small(title, r.x + 30, y, (140, 200, 255))
        y += 22
        for keys, desc in rows:
            draw_small(keys, r.x + 40, y, YELLOW)
            draw_small(desc, r.x + 230, y, LIGHT_GRAY)
            y += 20
        y += 12
    btn_controls_back.draw(screen)

#Drive mode sidebar - ui.py
# Match clock: a 15 second autonomous, then 1:45 of driver control, the
# lengths used for Override. The last 10 seconds of driver control are the
# endgame. When time runs out the robot stops taking driver input, so a
# practice run ends the way a real match does.
MATCH_AUTO_S = 15.0
MATCH_DRIVER_S = 105.0
MATCH_ENDGAME_S = 10.0
match_phase = "idle"      # idle / auto / driver / over
match_time = 0.0          # seconds since the match started

def start_match():
    global match_phase, match_time
    match_phase, match_time = "auto", 0.0
    restore_match_field()
    # A match begins with both robots on their start spots, facing their start
    # directions, and with nothing running. Whatever the last run left behind
    # (speed, a half-done intake) doesn't carry over.
    bot.reset_to_start()
    apply_blocker_start()
    bot.intake_state = bot.outtake_state = "off"

def stop_match():
    global match_phase, match_time
    match_phase, match_time = "idle", 0.0

def action_toggle_match():
    if match_phase in ("auto", "driver"):
        stop_match()
    else:
        start_match()

def update_match_clock(dt):
    # Only called while the sim is actually running (Drive mode, not paused),
    # so pausing freezes the clock
    global match_phase, match_time
    if match_phase not in ("auto", "driver"):
        return
    match_time += dt
    if match_time >= MATCH_AUTO_S + MATCH_DRIVER_S:
        match_phase = "over"
        match_time = MATCH_AUTO_S + MATCH_DRIVER_S
    elif match_time >= MATCH_AUTO_S:
        match_phase = "driver"

def match_clock_text():
    # (text, color) for the clock bar, or None when no match is running
    if match_phase == "idle":
        return None
    if match_phase == "over":
        return "MATCH OVER", (255, 110, 110)
    if match_phase == "auto":
        left = MATCH_AUTO_S - match_time
        label, col = "AUTO", CYAN
    else:
        left = MATCH_AUTO_S + MATCH_DRIVER_S - match_time
        endgame = left <= MATCH_ENDGAME_S
        label, col = ("ENDGAME", ORANGE) if endgame else ("DRIVER", GREEN)
    left = max(0, math.ceil(left))
    return f"{label}  {left // 60}:{left % 60:02d}", col

def draw_match_clock():
    info = match_clock_text()
    if info is None:
        return
    rect = pygame.Rect(FIELD_PIXELS - 175, 10, 165, 30)
    draw_hud_bar("clock", rect, info[0], info[1])

def set_drive_tank(): sim.settings["drive_mode"] = "tank"; save_settings()
def set_drive_arcade(): sim.settings["drive_mode"] = "arcade"; save_settings()
def set_drive_custom(): sim.settings["drive_mode"] = "custom"; save_settings()
def set_input_keyboard(): sim.settings["input_mode"] = "keyboard"; save_settings()
def set_input_controller():
    sim.settings["input_mode"] = "controller"
    save_settings()
    if joystick is None:
        show_toast("No controller found - plug it in")
def action_reset(): bot.reset_to_start()
def action_reset_center(): bot.reset_to_center()
def action_run_auton(): 
    if not sim.auton_running: sim.auton_mode = True
def toggle_blocker():
    blocker.disable() if blocker.enabled else blocker.enable()
# ===debug view toggle (V key, Drive mode) - for DEV_JOURNAL screenshots===
DEBUG_VIEW_MODES = ["calc", "grid", "all"]
def cycle_debug_view():
    idx = DEBUG_VIEW_MODES.index(sim.debug_view_mode)
    sim.debug_view_mode = DEBUG_VIEW_MODES[(idx + 1) % len(DEBUG_VIEW_MODES)]

def cycle_nav_mode():
    # N key in Drive mode - lets the two navigation modes actually get
    # driven and compared back to back instead of just reading about the
    # difference. Not saved to settings on purpose - this resets to
    # "reactive" every run since it's still just a testing toggle, not a
    # feature the user picks and keeps.
    idx = blocker.NAV_MODES.index(blocker.nav_mode)
    blocker.set_nav_mode(blocker.NAV_MODES[(idx + 1) % len(blocker.NAV_MODES)])
def update_blocker_diff(val):
    diff = val.lower()
    blocker.set_difficulty(diff) #Lowercase the selected option ("Easy" to "easy") to match the blocker class difficulty dictionary
    sim.settings["blocker_difficulty"] = diff
    save_settings()

def update_blocker_style(val):
    style = val.lower()
    blocker.set_style(style)  # same lowercase-to-match-dict pattern as difficulty above
    sim.settings["blocker_style"] = style
    save_settings()

btn_blocker = UIButton(FIELD_PIXELS + 20, 400, 130, 28, "Toggle Blocker", action_callback=toggle_blocker)
diff_list = ["Easy", "Medium", "Hard"]
curr_diff = sim.settings.get("blocker_difficulty").capitalize()
blocker_diff_dropdown = UIDropdown(FIELD_PIXELS + 160, 400, 130, 28, diff_list, diff_list.index(curr_diff), update_blocker_diff)

# Play style - foundations only (Attack/Defend actually differ, Mix is not
# differentiated from Attack yet, see blocking_bot.py's _pick_aim_point).
# Sits at y=440, clear of everything else in the drive sidebar - the next
# fixed element down is "Bot Storage" at y=680.
style_list = ["Attack", "Defend", "Mix"]
curr_style = sim.settings.get("blocker_style", "attack").capitalize()
blocker_style_dropdown = UIDropdown(FIELD_PIXELS + 20, 440, 270, 28, style_list, style_list.index(curr_style), update_blocker_style)

btn_drive_tank = UIButton(FIELD_PIXELS + 20, 70, 90, 26, "Tank", action_callback=set_drive_tank)
btn_drive_arcade = UIButton(FIELD_PIXELS + 120, 70, 90, 26, "Arcade", action_callback=set_drive_arcade)
btn_drive_custom = UIButton(FIELD_PIXELS + 220, 70, 90, 26, "Custom", action_callback=set_drive_custom)

btn_input_key = UIButton(FIELD_PIXELS + 20, 110, 100, 26, "Keyboard", action_callback=set_input_keyboard)
btn_input_ctrl = UIButton(FIELD_PIXELS + 140, 110, 100, 26, "Controller", action_callback=set_input_controller)

btn_reset = UIButton(FIELD_PIXELS + 20, 240, 130, 28, "Reset Robot", action_callback=action_reset)
btn_reset_center = UIButton(FIELD_PIXELS + 180, 240, 130, 28, "Reset Center", action_callback=action_reset_center)
btn_auton = UIButton(FIELD_PIXELS + 20, 280, 290, 28, "Run Autonomous", action_callback=action_run_auton)

btn_match = UIButton(FIELD_PIXELS + 20, 500, 290, 28, "Start Match", action_callback=action_toggle_match)
btn_reset.default_color = (180, 60, 60) # Red
btn_reset_center.default_color = (80, 80, 180) # Blue
btn_auton.default_color = GREEN

drive_ui = [btn_drive_tank, btn_drive_arcade, btn_drive_custom, btn_input_key, btn_input_ctrl, btn_reset, btn_reset_center, btn_auton, btn_match, btn_blocker, blocker_diff_dropdown, blocker_style_dropdown]

#Edit 1 - ui.py
def set_field_image(): sim.settings["field_source"] = "image"; save_settings()
def set_field_custom(): sim.settings["field_source"] = "custom"; save_settings()
def action_add_shape():
    cx, cy = FIELD_INCHES / 2, FIELD_INCHES / 2
    if sim.add_shape_type == "rect":
        sim.shapes.append({"type": "rect", "x": cx - 6, "y": cy - 6, "w": 12, "h": 12, "angle": 0.0, "color": (150,150,150), "body_type": "static"})
    elif sim.add_shape_type == "goal":
        # A goal is a square zone the robot drives over. It has no physics at
        # all, so nothing collides with it and the Blocker plans straight through.
        sim.shapes.append({"type": "rect", "x": cx - 9, "y": cy - 9, "w": 18, "h": 18, "angle": 0.0, "color": (150,150,150), "body_type": "goal"})
    elif sim.add_shape_type == "toggle":
        # A lever that belongs to whoever flipped it last. The color chosen
        # here is who owns it at the start: gray for nobody, red or blue.
        sim.shapes.append({"type": "rect", "x": cx - 7, "y": cy - 7, "w": 14, "h": 14, "angle": 0.0, "color": (150,150,150), "body_type": "toggle"})
    elif sim.add_shape_type == "loader":
        # Where a human player feeds pieces in. Like a goal it has no physics.
        # Its "mass" number is how many pieces it holds (see loader_supply), which
        # keeps loaders inside the existing save and share-code formats.
        sim.shapes.append({"type": "rect", "x": cx - 7, "y": cy - 7, "w": 14, "h": 14, "angle": 0.0, "color": (150,150,150), "body_type": "loader", "mass": 6.0})
    else:
        sim.shapes.append({"type": "circ", "x": cx, "y": cy, "radius": 6, "color": (150,150,150), "body_type": "dynamic"})
    sim.selected_shape_idx = len(sim.shapes) - 1
    sim.multi_selected = []
    save_field_data()
def action_delete_shape():
    if not delete_selected_shapes():
        show_toast("Select a shape to delete first")
def toggle_physics_mode():
    if sim.selected_shape_idx is not None:
        s = sim.shapes[sim.selected_shape_idx]
        curr = s.get("body_type", "static")
        if curr in ("goal", "loader", "toggle"):
            show_toast(f"A {curr} has no physics mode to change")
            return
        # Cycle through: static -> passthrough -> dynamic -> static
        s["body_type"] = "passthrough" if curr == "static" else "dynamic" if curr == "passthrough" else "static"
        save_field_data()
def toggle_layer_height():
    if sim.selected_shape_idx is not None:
        s = sim.shapes[sim.selected_shape_idx]
        if s.get("body_type") == "passthrough":
            s["is_overpass"] = not s.get("is_overpass", False)
            save_field_data()
        elif s.get("body_type") == "goal":
            i = GOAL_SCORE_MODES.index(goal_score_from(s))
            s["score_from"] = GOAL_SCORE_MODES[(i + 1) % len(GOAL_SCORE_MODES)]
            save_field_data()

btn_field_img = UIButton(FIELD_PIXELS + 20, 85, 120, 26, "Image", action_callback=set_field_image)
btn_field_cust = UIButton(FIELD_PIXELS + 160, 85, 120, 26, "Custom", action_callback=set_field_custom)
btn_add_shape = UIButton(FIELD_PIXELS + 20, 145, 140, 26, "Add Shape", action_callback=action_add_shape)
btn_del_shape = UIButton(FIELD_PIXELS + 180, 145, 120, 26, "Delete Shape", action_callback=action_delete_shape)
btn_del_shape.default_color = (180, 60, 60) # Red

shape_panel_y = 245
btn_phys_toggle = UIButton(FIELD_PIXELS + 20, shape_panel_y + 95, 180, 22, "STATIC (WALL)", action_callback=toggle_physics_mode)
btn_layer_toggle = UIButton(FIELD_PIXELS + 220, shape_panel_y + 95, 110, 22, "LOW (GROUND)", action_callback=toggle_layer_height)

edit_buttons_ui = [btn_field_img, btn_field_cust, btn_add_shape, btn_del_shape]
edit_inspector_ui = [btn_phys_toggle, btn_layer_toggle]

#Studio 1 - ui.py
def update_rlen(val):
    try: bot.length = max(6.0, min(bot.max_size, float(val)))
    except: pass
def update_rwid(val):
    try: bot.track_width = max(6.0, min(bot.max_size, float(val)))
    except: pass
def update_cartridge(val):
    # Extracts "red", "green", or "blue" from the dropdown string
    color = val.split(" ")[0].lower() 
    sim.settings["motor_cartridge"] = color
    bot.calculate_max_speed(color)
    save_settings()
def update_wrad(val): #Wheel radius
    try: 
        bot.wheel_radius = max(1.0, min(3.0, float(val)))
        bot.wheel_circ = 2 * math.pi * bot.wheel_radius
        bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green"))
        studio_wrad_box.value = f"{bot.wheel_radius:.3f}" # Update the text box visually
    except: pass
def set_preset_275(): update_wrad("1.375")
def set_preset_325(): update_wrad("1.625")
def set_preset_400(): update_wrad("2.000")
def update_gin(val):
    try: bot.gear_in = int(max(1, float(val))); bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green")); save_settings()
    except: pass
def update_gout(val):
    try: bot.gear_out = int(max(1, float(val))); bot.calculate_max_speed(sim.settings.get("motor_cartridge", "green")); save_settings()
    except: pass
def update_mass(val):
    try: bot.total_mass = max(1.0, float(val)); save_settings()
    except: pass

studio_len_box = UITextbox(FIELD_PIXELS + 20, 115, 100, 24, "Length (in)", str(bot.length), update_rlen)
studio_wid_box = UITextbox(FIELD_PIXELS + 140, 115, 100, 24, "Width (in)", str(bot.track_width), update_rwid)

# Stats based on current settings
cart_idx = {"red": 0, "green": 1, "blue": 2}.get(sim.settings.get("motor_cartridge", "green"), 1)
cartridge_dropdown = UIDropdown(FIELD_PIXELS + 20, 330, 180, 24, ["Red (100 RPM)", "Green (200 RPM)", "Blue (600 RPM)"], cart_idx, update_cartridge)

studio_wrad_box = UITextbox(FIELD_PIXELS + 20, 160, 100, 24, "Wheel's radius (in)", str(bot.wheel_radius), update_wrad)
btn_w275 = UIButton(FIELD_PIXELS + 130, 160, 55, 24, "2.75\"", action_callback=set_preset_275)
btn_w325 = UIButton(FIELD_PIXELS + 190, 160, 55, 24, "3.25\"", action_callback=set_preset_325)
btn_w400 = UIButton(FIELD_PIXELS + 250, 160, 55, 24, "4.00\"", action_callback=set_preset_400)

studio_gin_box = UITextbox(FIELD_PIXELS + 20, 225, 70, 24, "In (teeth)", str(bot.gear_in), update_gin)
studio_gout_box = UITextbox(FIELD_PIXELS + 110, 225, 70, 24, "Out (teeth)", str(bot.gear_out), update_gout)
studio_mass_box = UITextbox(FIELD_PIXELS + 20, 275, 100, 24, "Robot's mass (lbs)", str(bot.total_mass), update_mass)

studio_1_ui = [studio_len_box, studio_wid_box, cartridge_dropdown, studio_wrad_box, btn_w275, btn_w325, btn_w400, studio_gin_box, studio_gout_box, studio_mass_box]

def upd_sx(val): 
    try: sim.shapes[sim.selected_shape_idx]["x"] = float(val); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sy(val): 
    try: sim.shapes[sim.selected_shape_idx]["y"] = float(val); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sw(val): 
    try: sim.shapes[sim.selected_shape_idx]["w"] = max(1.0, float(val)); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sh(val): 
    try: sim.shapes[sim.selected_shape_idx]["h"] = max(1.0, float(val)); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sa(val): 
    try: sim.shapes[sim.selected_shape_idx]["angle"] = float(val); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sr(val): 
    try: sim.shapes[sim.selected_shape_idx]["radius"] = max(1.0, float(val)); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sm(val): 
    try: sim.shapes[sim.selected_shape_idx]["mass"] = max(0.1, float(val)); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_sf(val): 
    try: sim.shapes[sim.selected_shape_idx]["friction"] = max(0.0, min(1.0, float(val))); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass
def upd_se(val): 
    try: sim.shapes[sim.selected_shape_idx]["elasticity"] = max(0.0, min(1.0, float(val))); save_field_data(); sync_custom_obstacles_to_physics()
    except: pass

box_sx = UITextbox(FIELD_PIXELS + 20, shape_panel_y + 15, 80, 22, "X", "", upd_sx)
box_sy = UITextbox(FIELD_PIXELS + 120, shape_panel_y + 15, 80, 22, "Y", "", upd_sy)
box_sw = UITextbox(FIELD_PIXELS + 20, shape_panel_y + 55, 80, 22, "W", "", upd_sw)
box_sh = UITextbox(FIELD_PIXELS + 120, shape_panel_y + 55, 80, 22, "H", "", upd_sh)
box_sr = UITextbox(FIELD_PIXELS + 220, shape_panel_y + 15, 80, 22, "Radius", "", upd_sr)
box_sa = UITextbox(FIELD_PIXELS + 220, shape_panel_y + 15, 80, 22, "Angle", "", upd_sa)
box_sm = UITextbox(FIELD_PIXELS + 220, shape_panel_y + 140, 80, 22, "Mass (lbs)", "", upd_sm)
box_sf = UITextbox(FIELD_PIXELS + 120, shape_panel_y + 140, 80, 22, "Friction", "", upd_sf)
box_se = UITextbox(FIELD_PIXELS + 20, shape_panel_y + 140, 80, 22, "Bounce", "", upd_se)

def upd_rx(val): 
    try: bot.start_pose = (float(val), bot.start_pose[1], bot.start_pose[2]); save_field_data(); bot.reset_to_start()
    except: pass
def upd_ry(val): 
    try: bot.start_pose = (bot.start_pose[0], float(val), bot.start_pose[2]); save_field_data(); bot.reset_to_start()
    except: pass
def upd_ba(val):
    try:
        blocker.start_angle = float(val) % 360.0
        save_field_data()
        apply_blocker_start()
    except ValueError:
        pass

def upd_ra(val): 
    try: bot.start_pose = (bot.start_pose[0], bot.start_pose[1], float(val)); save_field_data(); bot.reset_to_start()
    except: pass

robot_start_y = shape_panel_y + 250
box_rx = UITextbox(FIELD_PIXELS + 20, robot_start_y + 20, 80, 22, "Start X", "", upd_rx)
box_ry = UITextbox(FIELD_PIXELS + 120, robot_start_y + 20, 80, 22, "Start Y", "", upd_ry)
box_ra = UITextbox(FIELD_PIXELS + 220, robot_start_y + 20, 80, 22, "Start θ", "", upd_ra)
box_ba = UITextbox(FIELD_PIXELS + 20, robot_start_y + 195, 80, 22, "Blocker θ", "", upd_ba)
box_rlen = UITextbox(FIELD_PIXELS + 120, robot_start_y + 60, 80, 22, "Chassis L", "", update_rlen) # Reuses studio callback!
box_rwid = UITextbox(FIELD_PIXELS + 20, robot_start_y + 60, 80, 22, "Chassis W", "", update_rwid) # Reuses studio callback!
btn_rsave = UIButton(FIELD_PIXELS + 20, robot_start_y + 95, 130, 26, "Save Start", action_callback=lambda: save_field_data())
btn_rsave.default_color = GREEN

# Blocker controls for Edit mode - separate widget objects from Drive
# mode's (different fixed positions, would overlap the shape-inspector
# panel otherwise), but pointing at the SAME callbacks, so toggling or
# changing difficulty here stays in sync automatically - state lives in
# blocker/sim.settings, not in the widgets themselves
btn_blocker_edit = UIButton(FIELD_PIXELS + 20, robot_start_y + 150, 130, 28, "Toggle Blocker", action_callback=toggle_blocker)
blocker_diff_dropdown_edit = UIDropdown(FIELD_PIXELS + 160, robot_start_y + 150, 130, 28, diff_list, diff_list.index(curr_diff), update_blocker_diff)

# Rendering list to loop through in draw_everything()
edit_shape_txt = [box_sx, box_sy, box_sw, box_sh, box_sr, box_sa, box_sm, box_sf, box_se]
edit_robot_ui = [box_rx, box_ry, box_ra, box_rlen, box_rwid, btn_rsave, box_ba]

#Studio 2 - ui.py
def toggle_outtake(): bot.has_outtake = not bot.has_outtake; save_settings()
def shift_out_in(): bot.outtake_offset = min(bot.outtake_length, bot.outtake_offset + 0.1); save_settings()
def shift_out_out(): bot.outtake_offset = max(0.0, bot.outtake_offset - 0.1); save_settings()

def toggle_intake(): bot.has_intake = not bot.has_intake; save_settings()
def shift_in_in(): bot.intake_offset = min(bot.intake_length, bot.intake_offset + 0.1); save_settings()
def shift_in_out(): bot.intake_offset = max(0.0, bot.intake_offset - 0.1); save_settings()
def toggle_delay(): bot.delay_flag = not bot.delay_flag; save_settings()

def update_owid(val):
    try: bot.outtake_width = max(5.0, min(bot.track_width, float(val))); save_settings()
    except: pass
def update_olen(val):
    try: bot.outtake_length = max(1.0, min(8.0, float(val))); save_settings()
    except: pass
def update_ospd(val):
    try: sim.settings["outtake_velocity"] = max(0.0, min(100.0, float(val))); save_settings()
    except: pass
def update_iwid(val):
    try: bot.intake_width = max(5.0, min(bot.track_width, float(val))); save_settings()
    except: pass
def update_ilen(val):
    try: bot.intake_length = max(1.0, min(8.0, float(val))); save_settings()
    except: pass
def update_ispd(val):
    try: sim.settings["intake_rev_velocity"] = max(0.0, min(100.0, float(val))); save_settings()
    except: pass
def update_icap(val):
    try: 
        cap = int(max(0, min(10, float(val))))
        sim.settings["max_capacity"] = cap; bot.max_capacity = cap; save_settings()
    except: pass
def update_tdelay(val):
    try: bot.timer_delay = max(0.0, min(10.0, float(val))); save_settings()
    except: pass

# Outtake
btn_out_toggle = UIButton(FIELD_PIXELS + 20, 125, 110, 24, "Toggle", action_callback=toggle_outtake)
box_owid = UITextbox(FIELD_PIXELS + 145, 125, 80, 24, "Width (in)", str(bot.outtake_width), update_owid)
box_olen = UITextbox(FIELD_PIXELS + 235, 125, 80, 24, "Depth (in)", str(bot.outtake_length), update_olen)
box_ospd = UITextbox(FIELD_PIXELS + 20, 173, 100, 24, "Eject Speed", str(sim.settings.get("outtake_velocity", 30.0)), update_ospd)
btn_out_shift_in = UIButton(FIELD_PIXELS + 20, 225, 35, 24, "<", action_callback=shift_out_in)
btn_out_shift_out = UIButton(FIELD_PIXELS + 60, 225, 35, 24, ">", action_callback=shift_out_out)

# Intake
btn_in_toggle = UIButton(FIELD_PIXELS + 20, 285, 110, 24, "Toggle", action_callback=toggle_intake)
box_iwid = UITextbox(FIELD_PIXELS + 140, 285, 80, 24, "Width (in)", str(bot.intake_width), update_iwid)
box_ilen = UITextbox(FIELD_PIXELS + 230, 285, 80, 24, "Depth (in)", str(bot.intake_length), update_ilen)
box_ispd = UITextbox(FIELD_PIXELS + 20, 333, 100, 24, "Eject Speed", str(sim.settings.get("intake_rev_velocity", 30.0)), update_ispd)
box_icap = UITextbox(FIELD_PIXELS + 20, 435, 60, 24, "Max Capacity", str(sim.settings.get("max_capacity", 3)), update_icap)
btn_in_shift_in = UIButton(FIELD_PIXELS + 20, 385, 35, 24, "<", action_callback=shift_in_in)
btn_in_shift_out = UIButton(FIELD_PIXELS + 60, 385, 35, 24, ">", action_callback=shift_in_out)

# Delay
btn_delay_toggle = UIButton(FIELD_PIXELS + 20, 495, 110, 24, "Toggle", action_callback=toggle_delay)
box_tdelay = UITextbox(FIELD_PIXELS + 145, 495, 80, 24, "Delay (s)", str(bot.timer_delay), update_tdelay)

# Rendering list to loop through in draw_everything()
studio_2_outtake_ui = [btn_out_toggle, box_owid, box_olen, box_ospd, btn_out_shift_in, btn_out_shift_out]
studio_2_intake_ui = [btn_in_toggle, box_iwid, box_ilen, box_ispd, box_icap, btn_in_shift_in, btn_in_shift_out]
studio_2_delay_ui = [btn_delay_toggle, box_tdelay]

#Old functions
def draw_text(text, x, y, color=WHITE, font=FONT):
    screen.blit(font.render(text, True, color), (x, y))

def draw_small(text, x, y, color=WHITE):
    screen.blit(SMALL_FONT.render(text, True, color), (x, y))

#===See-through HUD bars===
# The status bar and the selection hint sit on top of the field, so a solid
# bar hides whatever is under it (a shape dragged to the top edge, say).
# The bar is drawn translucent, and fades to nearly nothing while the mouse
# is over it so the user can see and grab what's behind it. The text stays
# solid, with a 1px shadow so it still reads once the bar has faded.
HUD_BAR_ALPHA = 170         # about 2/3 opaque
HUD_BAR_HOVER_ALPHA = 30    # barely there under the mouse
hud_bar_alpha = {}

# Points for pieces sitting in goals, following the Override rules: each
# red or blue piece is worth 5 to its own alliance, and each yellow piece is
# worth 10 to whoever owns it. A yellow piece is owned by the alliance its
# goal's quadrant toggle is set to, but only while no robot is touching that
# toggle. A goal belongs to the quadrant of the nearest toggle. A goal in the
# middle of the field is the Midfield goal, which has its own rule.
# These numbers and colors sit together so another game can change them.
SCORE_RED, SCORE_BLUE, SCORE_YELLOW = (255, 80, 80), (80, 80, 255), (255, 220, 0)
POINTS_PER_PIECE = 5
POINTS_PER_YELLOW = 10
MIDFIELD_HALF_IN = 24   # how far each point of the center diamond reaches from the field's center. The official drawing puts the points on the tile line crossings, one 24 in tile away
POINTS_PER_MIDFIELD_ROBOT = 8

def in_midfield(x, y):
    # The Midfield is a diamond (a square turned 45 degrees), like the tape
    # lines on the real field. A spot is inside when its distance from the
    # center, counted straight across plus straight up, is within the reach
    c = FIELD_INCHES / 2
    return abs(x - c) + abs(y - c) <= MIDFIELD_HALF_IN

def midfield_robots():
    # How many robots of each alliance are at least partly inside the
    # Midfield diamond: (red, blue). The user's robot plays the chosen
    # alliance and the Blocker plays the other one.
    counts = {"red": 0, "blue": 0}
    mine = sim.settings.get("alliance", "red")
    theirs = "blue" if mine == "red" else "red"
    c = FIELD_INCHES / 2
    for side, r in ((mine, bot), (theirs, blocker if blocker.enabled else None)):
        if r is None:
            continue
        # The robot is treated as a square with half-size "half". Sliding that
        # square around the diamond's edge gives an eight-sided zone for the
        # robot's center: no farther than the diamond's reach plus "half"
        # either way across, and plus "2 x half" for across and up together
        half = max(r.length, r.track_width) / 2
        dx, dy = abs(r.x - c), abs(r.y - c)
        if (dx <= MIDFIELD_HALF_IN + half and dy <= MIDFIELD_HALF_IN + half
                and dx + dy <= MIDFIELD_HALF_IN + 2 * half):
            counts[side] += 1
    return counts["red"], counts["blue"]

def toggle_owner(toggle):
    # "red" / "blue" if the toggle is set to a side and nobody is touching it, else None
    if toggle.get("touched", False):
        return None
    col = tuple(toggle.get("tstate", toggle["color"]))
    for name, c in ALLIANCE_COLORS.items():
        if col == c:
            return name
    return None

def goal_yellow_owner(goal):
    # Who gets the yellow pieces in this goal: "red", "blue" or None
    cx, cy = goal["x"] + goal["w"] / 2, goal["y"] + goal["h"] / 2
    if in_midfield(cx, cy):
        # The Midfield goal is decided by who has more robots in the
        # Midfield when the match ends, so it's "pending" until then
        if match_phase != "over":
            return "pending"
        red_n, blue_n = midfield_robots()
        return "red" if red_n > blue_n else "blue" if blue_n > red_n else None
    nearest = nearest_toggle(cx, cy)
    return toggle_owner(nearest) if nearest is not None else None

def goal_scores():
    # (red points, blue points, yellow pieces nobody owns, Midfield yellow still to be decided)
    pts = {"red": 0, "blue": 0}
    open_yellow = pending_yellow = 0
    for g in sim.shapes:
        if g.get("body_type") != "goal":
            continue
        owner = None
        owner_known = False
        for col in g.get("stack", ()):
            col = tuple(col)
            if col == SCORE_RED: pts["red"] += POINTS_PER_PIECE
            elif col == SCORE_BLUE: pts["blue"] += POINTS_PER_PIECE
            elif col == SCORE_YELLOW:
                if not owner_known:
                    owner, owner_known = goal_yellow_owner(g), True
                if owner is None: open_yellow += 1
                elif owner == "pending": pending_yellow += 1
                else: pts[owner] += POINTS_PER_YELLOW
    if match_phase == "over":
        # Robots that end the match in the Midfield score for their alliance
        red_n, blue_n = midfield_robots()
        pts["red"] += red_n * POINTS_PER_MIDFIELD_ROBOT
        pts["blue"] += blue_n * POINTS_PER_MIDFIELD_ROBOT
    return pts["red"], pts["blue"], open_yellow, pending_yellow

def draw_score_bar():
    # Only shows up on a field that has a goal, so ordinary practice maps
    # don't get a score box they can't use
    if not any(g.get("body_type") == "goal" for g in sim.shapes):
        return
    red, blue, open_yellow, pending_yellow = goal_scores()
    parts = [("SCORE", WHITE), (f"Red {red}", SCORE_RED), (f"Blue {blue}", (130, 130, 255))]
    if open_yellow:
        parts.append((f"Unclaimed yellow x{open_yellow}", SCORE_YELLOW))
    if pending_yellow:
        parts.append((f"Midfield yellow x{pending_yellow} (at end)", SCORE_YELLOW))
    rect = pygame.Rect(10, 46, 395, 26)
    draw_hud_bar("score", rect, "", WHITE)
    x = rect.x + 8
    for text, col in parts:
        label = SMALL_FONT.render(text, True, col)
        shadow = SMALL_FONT.render(text, True, (0, 0, 0))
        y = rect.y + (rect.h - label.get_height()) // 2
        screen.blit(shadow, (x + 1, y + 1))
        screen.blit(label, (x, y))
        x += label.get_width() + 22

def draw_hud_bar(key, rect, text, text_color):
    mx, my = pygame.mouse.get_pos()
    target = HUD_BAR_HOVER_ALPHA if rect.collidepoint(mx, my) else HUD_BAR_ALPHA
    cur = hud_bar_alpha.get(key, HUD_BAR_ALPHA)
    # Eases toward the target a bit each frame so it fades instead of popping
    cur += (target - cur) * 0.25
    if abs(target - cur) < 1:
        cur = target
    hud_bar_alpha[key] = cur

    bar = pygame.Surface(rect.size, pygame.SRCALPHA)
    pygame.draw.rect(bar, (20, 20, 28, int(cur)), bar.get_rect(), border_radius=4)
    screen.blit(bar, rect.topleft)

    label = SMALL_FONT.render(text, True, text_color)
    shadow = SMALL_FONT.render(text, True, (0, 0, 0))
    tx = rect.x + 8
    ty = rect.y + (rect.h - label.get_height()) // 2
    screen.blit(shadow, (tx + 1, ty + 1))
    screen.blit(label, (tx, ty))

def draw_textbox(rect, label, value, is_active):
    pygame.draw.rect(screen, WHITE if is_active else LIGHT_GRAY, rect, border_radius=4)
    pygame.draw.rect(screen, BLACK, rect, 1, border_radius=4)
    draw_small(label, rect.x, rect.y - 16, LIGHT_GRAY)
    screen.blit(SMALL_FONT.render(str(value), True, BLACK), (rect.x + 4, rect.y + 3))

def draw_ui_list(elements, surface):
    # Same two-pass fix used for drive_ui's diff/style dropdown overlap
    # (Sep 28 bug), pulled out into one shared function instead of copying
    # the same two loops everywhere a UI list might contain a dropdown.
    # Closed elements draw first in their normal order, then any dropdown
    # that's actually open gets a second pass on top of everything else -
    # so an open dropdown can never end up buried under something drawn
    # right after it in the list, regardless of where in the list either
    # one sits.
    for element in elements:
        if not (isinstance(element, UIDropdown) and element.is_open):
            element.draw(surface)
    for element in elements:
        if isinstance(element, UIDropdown) and element.is_open:
            element.draw(surface)

def draw_everything():
    mx, my = pygame.mouse.get_pos()
    m_fx = mx / SCALE if (0 <= mx < FIELD_PIXELS and 0 <= my < FIELD_PIXELS) else -1
    m_fy = (FIELD_PIXELS - my) / SCALE if (0 <= mx < FIELD_PIXELS and 0 <= my < FIELD_PIXELS) else -1

    #Background layer for Studio mode
    if sim.current_mode == "studio":
        # Render new "Studio" canvas
        screen.fill((245, 245, 250), (0, 0, FIELD_PIXELS, FIELD_PIXELS))
        # Draw blueprint grid lines
        for x in range(0, FIELD_PIXELS, 40):
            pygame.draw.line(screen, (225, 225, 235), (x, 0), (x, FIELD_PIXELS), 1)
        for y in range(0, FIELD_PIXELS, 40):
            pygame.draw.line(screen, (225, 225, 235), (0, y), (FIELD_PIXELS, y), 1)
            
        # Studio Mode Header
        pygame.draw.rect(screen, (30, 30, 40), (10, 10, 395, 30), border_radius=4)
        draw_small("WORKSHOP: ROBOT DESIGN STUDIO", 18, 18, ORANGE)
   
    # Background layer
    if sim.settings["field_source"] == "image":
        screen.blit(field_img, (0, 0))
    else:
        screen.fill((230, 230, 230), (0, 0, FIELD_PIXELS, FIELD_PIXELS))
        for i in range(7):
            pygame.draw.line(screen, GRID_DARK, (int(i * 24 * SCALE), 0), (int(i * 24 * SCALE), FIELD_PIXELS), 1)
            pygame.draw.line(screen, GRID_DARK, (0, FIELD_PIXELS - int(i * 24 * SCALE)), (FIELD_PIXELS, FIELD_PIXELS - int(i * 24 * SCALE)), 1)
    
    pygame.draw.rect(screen, (50, 50, 60), (0, 0, FIELD_PIXELS, FIELD_PIXELS), 5) #Drawing a border around the field (5px)
    
    # Midfield zone: the diamond the match-end midfield points are scored in.
    # Drawn under the objects so it never hides anything, and a little
    # stronger and yellow while a robot is inside it
    if sim.settings["field_source"] == "custom" and sim.current_mode != "studio":
        mid = FIELD_INCHES / 2
        reach = MIDFIELD_HALF_IN
        pts = [(int((mid + dx) * SCALE), int(FIELD_PIXELS - (mid + dy) * SCALE))
               for dx, dy in ((reach, 0), (0, reach), (-reach, 0), (0, -reach))]
        occupied = sum(midfield_robots()) > 0
        zone = pygame.Surface((FIELD_PIXELS, FIELD_PIXELS), pygame.SRCALPHA)
        tint = (255, 200, 0) if occupied else (90, 90, 110)
        pygame.draw.polygon(zone, (*tint, 55 if occupied else 28), pts)
        pygame.draw.polygon(zone, (*tint, 200 if occupied else 120), pts, 2)
        screen.blit(zone, (0, 0))

    # Elements Layer
    if sim.settings["field_source"] == "custom" and sim.current_mode != "studio":

        #Render individual shapes - Due to rendering priority so that Passthrough is rendered before everything to go under everthing
        def render_shape(i,s):
            if s.get("stored", False):
                return
            
            if s["type"] == "rect":
                surf = pygame.Surface((s["w"] * SCALE, s["h"] * SCALE), pygame.SRCALPHA)
            
                current_phys = s.get("body_type", "static") #Defualting to static, can be changed
                
                if current_phys == "toggle":
                    # A tinted box with a solid diamond in the owner's color: yellow
                    # (or gray) for nobody, red or blue once someone owns it
                    r, g, b = s.get("tstate", s["color"])
                    surf.fill((r, g, b, 45))
                    pygame.draw.rect(surf, (r, g, b), surf.get_rect(), 3)
                    cx_, cy_ = surf.get_width() // 2, surf.get_height() // 2
                    d = min(surf.get_width(), surf.get_height()) // 3
                    diamond = [(cx_, cy_ - d), (cx_ + d, cy_), (cx_, cy_ + d), (cx_ - d, cy_)]
                    pygame.draw.polygon(surf, (r, g, b), diamond)
                    pygame.draw.polygon(surf, (30, 30, 36), diamond, 2)
                    if s.get("touched", False):
                        # A robot is on it right now, so it wouldn't count for scoring yet
                        pygame.draw.rect(surf, WHITE, surf.get_rect(), 3)
                elif current_phys == "loader":
                    # A tinted box with a double border and a square badge of
                    # how many pieces are left, so it can't be mistaken for a goal
                    r, g, b = s["color"]
                    surf.fill((r, g, b, 55))
                    pygame.draw.rect(surf, (r, g, b), surf.get_rect(), 3)
                    pygame.draw.rect(surf, (r, g, b), surf.get_rect().inflate(-14, -14), 1)
                    left = s.get("left", loader_supply(s))
                    badge = SMALL_FONT.render(str(left), True, WHITE)
                    bc = pygame.Rect(0, 0, max(24, badge.get_width() + 10), 22)
                    bc.center = (surf.get_width() // 2, surf.get_height() // 2)
                    pygame.draw.rect(surf, (30, 30, 36), bc, border_radius=4)
                    pygame.draw.rect(surf, (r, g, b), bc, 2, border_radius=4)
                    surf.blit(badge, (bc.centerx - badge.get_width() // 2, bc.centery - badge.get_height() // 2))
                elif current_phys == "goal":
                    # See-through tint, a solid border and a count badge, so a
                    # goal never looks like a wall and the field shows through
                    r, g, b = s["color"]
                    surf.fill((r, g, b, 70))
                    pygame.draw.rect(surf, (r, g, b), surf.get_rect(), 3)
                    stack = s.get("stack", ())
                    # One dot per piece, in the order they went in (first 8; the badge has the full count)
                    for k, col in enumerate(stack[:8]):
                        dx = (k - (min(len(stack), 8) - 1) / 2) * 13
                        pygame.draw.circle(surf, col, (int(surf.get_width() / 2 + dx), int(surf.get_height() * 0.72)), 5)
                        pygame.draw.circle(surf, (30, 30, 36), (int(surf.get_width() / 2 + dx), int(surf.get_height() * 0.72)), 5, 1)
                    badge = SMALL_FONT.render(str(len(stack)), True, WHITE)
                    bc = (surf.get_width() // 2, surf.get_height() // 2)
                    pygame.draw.circle(surf, (30, 30, 36), bc, 12)
                    pygame.draw.circle(surf, (r, g, b), bc, 12, 2)
                    surf.blit(badge, (bc[0] - badge.get_width() // 2, bc[1] - badge.get_height() // 2))
                else:
                    surf.fill(s["color"])
                rot = pygame.transform.rotate(surf, s["angle"])
                rect = rot.get_rect(center=((s["x"] + s["w"]/2) * SCALE, FIELD_PIXELS - (s["y"] + s["h"]/2) * SCALE))
                screen.blit(rot, rect)
                if i == sim.selected_shape_idx or i in sim.multi_selected:
                    pygame.draw.rect(screen, YELLOW, rect, 2)

                if i == sim.selected_shape_idx:
                    red_px_x = int(s["x"] * SCALE)
                    red_px_y = int(FIELD_PIXELS - (s["y"] * SCALE))
                    #Dot represent XY cord
                    pygame.draw.circle(screen, RED, (red_px_x, red_px_y), 5)
                    pygame.draw.circle(screen, BLACK, (red_px_x, red_px_y), 5, 1)
                    #Resizing dot
                    white_px_x = int((s["x"] + s["w"]) * SCALE)
                    white_px_y = int(FIELD_PIXELS - ((s["y"] + s["h"]) * SCALE))
                    pygame.draw.circle(screen, WHITE, (white_px_x, white_px_y), 5)
                    pygame.draw.circle(screen, BLACK, (white_px_x, white_px_y), 5, 1)

            elif s["type"] == "circ":
                cx, cy = int(s["x"] * SCALE), int(FIELD_PIXELS - s["y"] * SCALE)
                radius_pixels = int(s["radius"] * SCALE)

                pygame.draw.circle(screen, s["color"], (cx, cy), radius_pixels)

                angle_rad = math.radians(s.get("angle", 0.0))
                line_end_x = cx + radius_pixels * math.cos(angle_rad)
                line_end_y = cy - radius_pixels * math.sin(angle_rad) #Subtract because Pygame +y is down
                
                pygame.draw.line(screen, WHITE, (cx, cy), (line_end_x, line_end_y), 2)
                
                if i == sim.selected_shape_idx or i in sim.multi_selected:
                    pygame.draw.circle(screen, YELLOW, (cx, cy), radius_pixels + 2, 2)

                if i == sim.selected_shape_idx:
                    red_px_x = int(s["x"] * SCALE)
                    red_px_y = int(FIELD_PIXELS - (s["y"] * SCALE))
                    #Dot representing XY cord
                    pygame.draw.circle(screen, RED, (red_px_x, red_px_y), 5)
                    pygame.draw.circle(screen, BLACK, (red_px_x, red_px_y), 5, 1)
                    #Resizing dot
                    white_px_x = int((s["x"] + s["radius"]) * SCALE)
                    white_px_y = red_px_y
                    pygame.draw.circle(screen, WHITE, (white_px_x, white_px_y), 5)
                    pygame.draw.circle(screen, BLACK, (white_px_x, white_px_y), 5, 1)

        # Draw by layer, not by the order shapes were added: Passthrough sits
        # under everything, then walls, then goals, then loose pieces. That
        # way a goal placed over a wall always shows on top of it.
        for layer in SHAPE_LAYERS:
            for i, s in enumerate(sim.shapes):
                if s.get("body_type", "static") == layer:
                    render_shape(i, s)

    # Robot Layer
    if sim.current_mode != "studio":
        stick_out_in = max(0.0, bot.intake_length - bot.intake_offset) if bot.has_intake else 0.0
        stick_out_out = max(0.0, bot.outtake_length - bot.outtake_offset) if bot.has_outtake else 0.0

        total_w_px = (bot.length + stick_out_in + stick_out_out) * SCALE
        max_subsystem_w = max(bot.track_width, bot.intake_width if bot.has_intake else 0.0, bot.outtake_width if bot.has_outtake else 0.0)
        total_h_px = max_subsystem_w * SCALE
        
        robot_surf = pygame.Surface((total_w_px, total_h_px), pygame.SRCALPHA)
        
        chassis_x = stick_out_out * SCALE
        chassis_y = (total_h_px - (bot.track_width * SCALE)) / 2
        chassis_rect = pygame.Rect(chassis_x, chassis_y, bot.length * SCALE, bot.track_width * SCALE)

        # Draw main chassis body
        pygame.draw.rect(robot_surf, CYAN if sim.current_mode == "drive" else ORANGE, chassis_rect)
        pygame.draw.line(robot_surf, WHITE, (chassis_rect.right - 2, chassis_rect.top), (chassis_rect.right - 2, chassis_rect.bottom), 4)
        
        # Draw intake subsystem (Front / Right)
        if bot.has_intake:
            intake_w_px = bot.intake_width * SCALE
            intake_l_px = bot.intake_length * SCALE
            offset_px = bot.intake_offset * SCALE
            intake_x = chassis_rect.right - offset_px
            intake_y = (total_h_px / 2) - (intake_w_px / 2)
            
            intake_surf = pygame.Surface((intake_l_px, intake_w_px), pygame.SRCALPHA)
            intake_surf.fill((0, 200, 255, 160))
            pygame.draw.rect(intake_surf, WHITE, (0, 0, intake_l_px, intake_w_px), 2)
            robot_surf.blit(intake_surf, (intake_x, intake_y))

        # Draw outtake subsystem (Rear / Left)
        if bot.has_outtake:
            outtake_w_px = bot.outtake_width * SCALE
            outtake_l_px = bot.outtake_length * SCALE
            out_offset_px = bot.outtake_offset * SCALE
            outtake_x = chassis_rect.left - outtake_l_px + out_offset_px
            outtake_y = (total_h_px / 2) - (outtake_w_px / 2)
            
            outtake_surf = pygame.Surface((outtake_l_px, outtake_w_px), pygame.SRCALPHA)
            outtake_surf.fill((200, 80, 220, 200))  # Purple translucent surface
            pygame.draw.rect(outtake_surf, (140, 120, 250), (0, 0, outtake_l_px, outtake_w_px), 2)
            robot_surf.blit(outtake_surf, (outtake_x, outtake_y))

        rot_bot = pygame.transform.rotate(robot_surf, bot.angle)
        
        # Calculate rotation pivot offset so the robot spins around its true center
        center_dx = ((stick_out_in - stick_out_out) * SCALE / 2) * math.cos(math.radians(bot.angle))
        center_dy = ((stick_out_in - stick_out_out) * SCALE / 2) * math.sin(math.radians(bot.angle))
        bot_center_x = (bot.x * SCALE) + center_dx
        bot_center_y = (FIELD_PIXELS - (bot.y * SCALE)) - center_dy
        
        bot_rect = rot_bot.get_rect(center=(bot_center_x, bot_center_y))
        screen.blit(rot_bot, bot_rect)
        if sim.current_mode == "edit": pygame.draw.rect(screen, YELLOW, bot_rect, 2)

        blocker.draw(screen, SCALE, FIELD_PIXELS,
                     debug_mode=(sim.debug_view_mode if sim.current_mode == "drive" else "none"),
                     player_bot=bot)

        if sim.current_mode == "edit" and blocker.enabled and blocker.style == "defend":
            # Resize handle on the dashed ring - white dot with a blue edge
            # so it reads as "grab me" against the ring's own blue.
            hpx, hpy = defend_handle_pixel()
            pygame.draw.circle(screen, (255, 255, 255), (hpx, hpy), 7)
            pygame.draw.circle(screen, (30, 90, 180), (hpx, hpy), 7, 2)

        if blocker.enabled and sim.current_mode == "drive":
            # Small always-visible label so a screenshot alone shows which
            # of the 3 debug views it's from, without having to caption it
            draw_small(f"Debug view (V to cycle): {sim.debug_view_mode}", 18, 92, LIGHT_GRAY)
            # Same idea for the nav mode test toggle - needs to be visible
            # while driving, otherwise there's no way to tell which mode is
            # actually running without checking the code. Sits right under
            # the debug view line, same 18px spacing as the rest of this
            # HUD stack - the DDA stat lines below got pushed down to match
            # instead of sitting on top of this.
            draw_small(f"Nav mode (N to cycle): {blocker.nav_mode}", 18, 110, LIGHT_GRAY)

        if blocker.enabled and sim.current_mode == "drive":
            # Debug-only markers for the breadcrumb trail (#1/#2) - one small
            # dot per recorded point, so it's actually visible while testing
            # instead of just trusting the list exists. Same coordinate flip
            # used everywhere else (field_pixels - y*scale).
            for (_, cx, cy) in bot.breadcrumbs:
                px = int(cx * SCALE)
                py = int(FIELD_PIXELS - cy * SCALE)
                pygame.draw.circle(screen, ORANGE, (px, py), 3)

        if blocker.enabled and sim.current_mode == "drive":
            # Debug-only readout for the new DDA stat tracking -- confirms
            # the numbers look sane before blocking_bot.py is wired to read
            # them. Safe to remove once that hookup is done and trusted.
            # Shifted down 18px from where these used to sit (110/128/146)
            # to make room for the nav mode line above without overlapping.
            stat_color = GREEN if bot.has_enough_stats else LIGHT_GRAY
            draw_small(f"Player avg speed: {bot.avg_speed:.1f} in/s", 18, 128, stat_color)
            draw_small(f"Player avg turn rate: {bot.avg_turn_rate:.1f} deg/s", 18, 146, stat_color)
            if not bot.has_enough_stats:
                draw_small("(warming up -- not enough data yet)", 18, 164, LIGHT_GRAY)

    if sim.settings["field_source"] == "custom" and sim.current_mode != "studio":
        for i, s in enumerate(sim.shapes):
            if s.get("body_type") == "passthrough" and s.get("is_overpass", False):
                render_shape(i, s)


    if sim.current_mode == "edit" and sim.multi_selected:
        # Light blue text on a see-through dark bar, same look as the status
        # bar up top, so it reads on the light default field and on images.
        hint_text = f"{len(sim.multi_selected)} selected - Arrows nudge, R rotate, Ctrl+D copy, Backspace delete, Ctrl+Z/Y undo/redo"
        hint_bar = pygame.Rect(10, 88, SMALL_FONT.size(hint_text)[0] + 16, SMALL_FONT.get_height() + 8)
        draw_hud_bar("selection_hint", hint_bar, hint_text, (140, 200, 255))

    # Selection box while it's being dragged - drawn last so it sits over
    # shapes and both bots.
    if sim.current_mode == "edit" and sim.marquee_start is not None:
        bx1, by1 = sim.marquee_start[0] * SCALE, FIELD_PIXELS - sim.marquee_start[1] * SCALE
        bx2, by2 = sim.marquee_end[0] * SCALE, FIELD_PIXELS - sim.marquee_end[1] * SCALE
        box_rect = pygame.Rect(min(bx1, bx2), min(by1, by2), abs(bx2 - bx1), abs(by2 - by1))
        box_fill = pygame.Surface((max(1, box_rect.w), max(1, box_rect.h)), pygame.SRCALPHA)
        box_fill.fill((255, 220, 40, 50))
        screen.blit(box_fill, box_rect.topleft)
        pygame.draw.rect(screen, YELLOW, box_rect, 1)

    # Tracks and indicates if user is in Driver vs Edit Mode
    mode_label = f"SYSTEM STATUS: {sim.current_mode.upper()} MODE"
    if sim.current_mode == "edit":
        status_color = ORANGE  
    else:
        status_color = CYAN
    
    # If autonomous scripting routine loop execution layer is active
    if sim.auton_running:
        mode_label = "SYSTEM STATUS: RUNNING AUTONOMOUS ROUTINE"
        status_color = GREEN

    # See-through dark strip for text readability over bright field assets
    draw_hud_bar("status", pygame.Rect(10, 10, 395, 30), mode_label, status_color)
    if sim.current_mode == "drive":
        draw_score_bar()
        draw_match_clock()
    
    # Control Side UI Column Render Processing
    pygame.draw.rect(screen, (25, 25, 25), (FIELD_PIXELS, 0, UI_WIDTH, WINDOW_HEIGHT))
    draw_text("Mode", FIELD_PIXELS + 20, 0, YELLOW)
    btn_mode_drive.default_color = GREEN if sim.current_mode == "drive" else LIGHT_GRAY
    btn_mode_edit.default_color = GREEN if sim.current_mode == "edit" else LIGHT_GRAY
    btn_mode_drive.draw(screen)
    btn_mode_edit.draw(screen)

    #Studio mode sidebar (Different set of buttons for Robot CAD)
    if sim.current_mode == "studio":
        studio_center_x = FIELD_PIXELS / 2
        studio_center_y = FIELD_PIXELS / 2
        
        # Draw robot chassis box
        cad_w = bot.length * SCALE
        cad_h = bot.track_width * SCALE
        cad_rect = pygame.Rect(studio_center_x - cad_w/2, studio_center_y - cad_h/2, cad_w, cad_h)
        pygame.draw.rect(screen, CYAN, cad_rect) 
        #Center origin crosshair
        pygame.draw.line(screen, WHITE, (studio_center_x - 15, studio_center_y), (studio_center_x + 15, studio_center_y), 1)
        pygame.draw.line(screen, WHITE, (studio_center_x, studio_center_y - 15), (studio_center_x, studio_center_y + 15), 1)
        # Render intake subsystem on CAD model
        if bot.has_intake:
            # Convert intake dimensions to pixel scale
            intake_w_px = bot.intake_width * SCALE
            intake_l_px = bot.intake_length * SCALE
            offset_px = bot.intake_offset * SCALE
            # Position at the front (right side) of the blueprint chassis
            intake_x = cad_rect.right - offset_px
            intake_y = studio_center_y - (intake_w_px / 2)
            intake_rect = pygame.Rect(intake_x, intake_y, intake_l_px, intake_w_px)
            # Draw intake roller structure
            pygame.draw.rect(screen, (30, 100, 160), intake_rect)  # Darker blue fill
            pygame.draw.rect(screen, CYAN, intake_rect, 2)         # Outline
        else:
            # Front direction indicator line
            pygame.draw.line(screen, WHITE, (cad_rect.right - 2, cad_rect.top), (cad_rect.right - 2, cad_rect.bottom), 4)
        # Render outtake subsystem on CAD model
        if bot.has_outtake:
            outtake_w_px = bot.outtake_width * SCALE
            outtake_l_px = bot.outtake_length * SCALE
            outtake_offset_px = bot.outtake_offset * SCALE
            # Position at the left side of the blueprint chassis
            outtake_x = cad_rect.left - outtake_l_px + outtake_offset_px
            outtake_y = studio_center_y - (outtake_w_px / 2)
            outtake_rect = pygame.Rect(outtake_x, outtake_y, outtake_l_px, outtake_w_px)
            # Draw outtake structure 
            pygame.draw.rect(screen, (120, 40, 140), outtake_rect)   
            pygame.draw.rect(screen, (200, 80, 220), outtake_rect, 2) 

        # Dimension labels on CAD canvas
        draw_small(f"L (Chasis): {bot.length:.1f}\"", cad_rect.centerx - 60, cad_rect.bottom + 8, DARK)
        draw_small(f"W (Chasis): {bot.track_width:.1f}\"", cad_rect.right + 15, cad_rect.centery - 6, DARK)

        if sim.current_page == "studio 1":
            # Header indicator
            draw_text("Robot Configuration", FIELD_PIXELS + 20, 65, ORANGE)
            pygame.draw.line(screen, DARK, (FIELD_PIXELS + 20, 90), (WINDOW_WIDTH - 20, 90), 2)
            
            draw_small("Drivetrain gear ratio:", FIELD_PIXELS + 20, 190, LIGHT_GRAY)
            draw_small("Motor Gear Cartridge:", FIELD_PIXELS + 20, 310, LIGHT_GRAY)

            # Draw all the components - same latent overlap risk as
            # drive_ui had (cartridge_dropdown sits ahead of studio_wrad_box/
            # btn_w275/etc in this list), so this goes through the same
            # shared fix even though nobody's actually reported it breaking
            # here yet
            draw_ui_list(studio_1_ui, screen)

        elif sim.current_page == "studio 2":
        # Header indicator
            draw_text("Intake/Outtake Configuration", FIELD_PIXELS + 20, 65, ORANGE)
            pygame.draw.line(screen, DARK, (FIELD_PIXELS + 20, 90), (WINDOW_WIDTH - 20, 90), 2)
            
            # --- Outtake System ---
            draw_small("Outtake system:", FIELD_PIXELS+20, btn_out_toggle.screen_rect.y - 20, LIGHT_GRAY)
            btn_out_toggle.text = "ENABLED" if bot.has_outtake else "DISABLED"
            btn_out_toggle.default_color = GREEN if bot.has_outtake else LIGHT_GRAY
            for element in studio_2_outtake_ui:
                # Only draw the extra settings if it is enabled!
                if element == btn_out_toggle or bot.has_outtake:
                    element.draw(screen)
            
            if bot.has_outtake:
                draw_small("Outtake offset:", FIELD_PIXELS + 20, btn_out_shift_in.screen_rect.y - 20, LIGHT_GRAY)
            
            # --- Intake System ---
            draw_small("Intake system:", FIELD_PIXELS+20, btn_in_toggle.screen_rect.y - 20, LIGHT_GRAY)
            btn_in_toggle.text = "ENABLED" if bot.has_intake else "DISABLED"
            btn_in_toggle.default_color = GREEN if bot.has_intake else LIGHT_GRAY
            for element in studio_2_intake_ui:
                if element == btn_in_toggle or bot.has_intake:
                    element.draw(screen)

            if bot.has_intake:
                draw_small("Intake offset:", FIELD_PIXELS + 20, btn_in_shift_in.screen_rect.y - 20, LIGHT_GRAY)
                # Max length warning
                stick_out_in = max(0.0, bot.intake_length - bot.intake_offset)
                stick_out_out = max(0.0, bot.outtake_length - bot.outtake_offset) if bot.has_outtake else 0.0
                total_L = bot.length + stick_out_in + stick_out_out
                draw_small(f"Total L: {total_L:.1f}\"", FIELD_PIXELS + 110, btn_in_shift_in.screen_rect.y + 5, RED if total_L > bot.max_size else GREEN)

            # --- Delay System ---
            draw_small("Scoring delay:", FIELD_PIXELS+20, btn_delay_toggle.screen_rect.y - 20, LIGHT_GRAY)
            btn_delay_toggle.text = "ENABLED" if bot.delay_flag else "DISABLED"
            btn_delay_toggle.default_color = GREEN if bot.delay_flag else LIGHT_GRAY
            for element in studio_2_delay_ui:
                if element == btn_delay_toggle or bot.delay_flag:
                    element.draw(screen)
                
        if sim.current_mode in ("studio", "edit"):
            btn_page_switch.text = "Back" if sim.current_page in ("studio 2", "edit 2") else "Next"
            btn_page_switch.draw(screen)

        studio_display_y = 700
        #Calculated performance section
        draw_small("Calculated Specs:", FIELD_PIXELS + 20, studio_display_y, LIGHT_GRAY)
        # Display calculated RPM
        active_cart = sim.settings.get("motor_cartridge", "green")
        motor_rpm = {"red": 100, "green": 200, "blue": 600}.get(active_cart, 200)
        bot.calculate_max_speed(active_cart)
        draw_small(f"Motor Speed: {motor_rpm} RPM", FIELD_PIXELS + 25, studio_display_y+25, YELLOW)
        draw_small(f"Output Speed: {bot.output_rpm:.1f} RPM ({bot.gear_in}t:{bot.gear_out}t)", FIELD_PIXELS + 25, studio_display_y+45, CYAN)
        # Display calculated top speed
        top_ips = bot.base_max_speed #inches per second
        top_fps = top_ips / 12.0 #feet per second
        draw_small(f"Top Speed: {top_ips:.1f} in/s ({top_fps:.1f} ft/s)", FIELD_PIXELS + 25, studio_display_y+65, GREEN)
    #Standart field sidebar (Only show buttons in Drive/Edit mode)
    else:
        # Dynamic settings selectors indicators map
        if sim.current_mode == "drive":
            btn_drive_tank.default_color = GREEN if sim.settings["drive_mode"] == "tank" else LIGHT_GRAY
            btn_drive_arcade.default_color = GREEN if sim.settings["drive_mode"] == "arcade" else LIGHT_GRAY
            btn_drive_custom.default_color = GREEN if sim.settings["drive_mode"] == "custom" else LIGHT_GRAY
            
            btn_input_key.default_color = YELLOW if sim.settings["input_mode"] == "keyboard" else LIGHT_GRAY
            btn_input_ctrl.default_color = YELLOW if sim.settings["input_mode"] == "controller" else LIGHT_GRAY
            
            btn_auton.default_color = GREEN if not sim.auton_running else LIGHT_GRAY
            btn_auton.text = "Run Autonomous" if not sim.auton_running else "Running..."
            running = match_phase in ("auto", "driver")
            btn_match.text = "Stop Match" if running else ("Restart Match" if match_phase == "over" else "Start Match")
            btn_match.default_color = (180, 60, 60) if running else (70, 140, 200)

            speed_slider.draw(screen)
            turn_slider.draw(screen)

            # Was two loops written out by hand here (the Sep 28 dropdown
            # overlap fix) - pulled into draw_ui_list() above so the same
            # fix can be reused on any other list that might mix a dropdown
            # in with other elements, instead of copy-pasting it again.
            draw_ui_list(drive_ui, screen)

            # Drive mode inventory HUD
            inv_y = 180
            draw_text("Bot Storage", FIELD_PIXELS + 20, inv_y+500, YELLOW)
            draw_small(f"Capacity: {len(bot.inventory)}/{bot.max_capacity}", FIELD_PIXELS + 160, inv_y + 504, LIGHT_GRAY)

            # Storage slot boxes
            for i in range(bot.max_capacity):
                slot_rect = pygame.Rect(FIELD_PIXELS + 20 + (i * 45), inv_y + 525, 38, 38)
                pygame.draw.rect(screen, (40, 40, 50), slot_rect, border_radius=6)
                pygame.draw.rect(screen, LIGHT_GRAY, slot_rect, 1, border_radius=6)
                
                #Draw stored item if present
                if i < len(bot.inventory):
                    s = bot.inventory[i]
                    box_cx, box_cy = slot_rect.center

                    if s["type"] == "circ":
                    # Cap visual radius so it fits comfortably inside slot box
                        visual_r = min(14, int(s["radius"] * 2.0))
                        pygame.draw.circle(screen, s["color"], (box_cx, box_cy), visual_r)
                    
                    elif s["type"] == "rect":
                        # Calculate aspect ratio scale to fit inside 28x28 max inner box
                        max_dim = max(s["w"], s["h"])
                        scale_factor = 26.0 / max_dim if max_dim > 0 else 1.0
                        
                        disp_w = int(s["w"] * scale_factor)
                        disp_h = int(s["h"] * scale_factor)
                        
                        icon_rect = pygame.Rect(0, 0, disp_w, disp_h)
                        icon_rect.center = (box_cx, box_cy)
                        pygame.draw.rect(screen, s["color"], icon_rect, border_radius=3)

                    timer_val = s.get("travel_timer", 0.0)
                    if timer_val > 0.0:
                        #Semi-transparent dark overlay over slot
                        timer_surf = pygame.Surface((38, 38), pygame.SRCALPHA)
                        timer_surf.fill((0, 0, 0, 160))
                        screen.blit(timer_surf, (slot_rect.x, slot_rect.y))
                        #Countdown text in slot
                        draw_small(f"{timer_val:.1f}s", slot_rect.x + 4, slot_rect.y + 11, YELLOW)
                    else:
                        #Indicator with color when finished
                        pygame.draw.rect(screen, s.get("color"), slot_rect, 2, border_radius=6)

            # HUD Intake/Outtake
            hud_y = inv_y + 140
            draw_text("Subsystems", FIELD_PIXELS + 20, hud_y, YELLOW)
            # Intake 
            
            if bot.intake_state == "in":
                intake_str, intake_color = "Intaking", GREEN
            elif bot.intake_state == "out":
                intake_str, intake_color = "Outtaking", GREEN
            else:
                intake_str, intake_color = "None", LIGHT_GRAY
            draw_small(f"Intake:  {intake_str}", FIELD_PIXELS + 20, hud_y + 24, intake_color)
            # Outtake 
            if bot.outtake_state == "out":
                outtake_str, outtake_color = "Scoring", GREEN
            else:
                outtake_str, outtake_color = "None", LIGHT_GRAY
            draw_small(f"Outtake: {outtake_str}", FIELD_PIXELS + 20, hud_y + 44, outtake_color)

            # Real-time speedometer
            speed_y = WINDOW_HEIGHT - 135
            draw_text("Telemetry", FIELD_PIXELS + 20, speed_y, YELLOW)
            curr_ips = abs(bot.current_speed)
            curr_fps = curr_ips / 12.0
            draw_small(f"Speed: {curr_ips:.1f} in/s ({curr_fps:.1f} ft/s)", FIELD_PIXELS + 20, speed_y + 22, GREEN)
            pygame.draw.line(screen, DARK, (FIELD_PIXELS + 20, speed_y + 40), (WINDOW_WIDTH - 20, speed_y + 40), 1)
            
        elif sim.current_mode == "edit":
            draw_small("X -->", FIELD_PIXELS - 50, FIELD_PIXELS - 22, BLACK)
            draw_small("^ Y", 8, 50, BLACK)
            draw_small("|", 8, 57, BLACK)

            for inch in range(12, 133, 12):
                px_val = int(inch * SCALE)

                line_color = (120, 120, 120)
                if inch % 24 == 0:
                    line_color = BLACK

                # X Axis (Bottom)
                pygame.draw.line(screen, line_color, (px_val, FIELD_PIXELS - 14), (px_val, FIELD_PIXELS - 6), 2)
                draw_small(f"{inch}\"", px_val - 10, FIELD_PIXELS - 28, line_color)

                # Y Axis (Left)
                line_y = FIELD_PIXELS - px_val #Flip the Y cords instead of pygame top left
                pygame.draw.line(screen, line_color, (6, line_y), (14, line_y), 2)
                draw_small(f"{inch}\"", 16, line_y - 6, line_color)

                if sim.current_mode in ("studio", "edit"):
                    btn_page_switch.text = "Back" if sim.current_page in ("studio 2", "edit 2") else "Next"
                    btn_page_switch.draw(screen)

            if sim.current_page == "edit 1":
                draw_small("Field Display Option:", btn_field_img.screen_rect.x, btn_field_img.screen_rect.y - 20, YELLOW)
                btn_field_img.default_color = GREEN if sim.settings["field_source"] == "image" else LIGHT_GRAY
                btn_field_cust.default_color = GREEN if sim.settings["field_source"] == "custom" else LIGHT_GRAY
                
                draw_small("Game Elements Customization:", btn_add_shape.screen_rect.x, btn_add_shape.screen_rect.y - 20, YELLOW)
                
                for element in edit_buttons_ui:
                    element.draw(screen)
                
                shape_dropdown.draw(screen) 

                draw_small("Blocker:", btn_blocker_edit.screen_rect.x, btn_blocker_edit.screen_rect.y - 20, YELLOW)
                btn_blocker_edit.default_color = GREEN if blocker.enabled else LIGHT_GRAY
                btn_blocker_edit.draw(screen)
                blocker_diff_dropdown_edit.draw(screen)
            
                # Inspector Panel selection layout loop context mapping logic
                if sim.selected_shape_idx is not None and 0 <= sim.selected_shape_idx < len(sim.shapes):
                    s = sim.shapes[sim.selected_shape_idx]
                    current_phys = s.get("body_type", "static")
                    
                    if s["type"] == "rect":
                        if not box_sx.is_active: box_sx.value = f"{s['x']:.1f}"
                        if not box_sy.is_active: box_sy.value = f"{s['y']:.1f}"
                        if not box_sw.is_active: box_sw.value = f"{s['w']:.1f}"
                        if not box_sh.is_active: box_sh.value = f"{s['h']:.1f}"
                        if not box_sa.is_active: box_sa.value = f"{s['angle']:.1f}"
                        for box in [box_sx, box_sy, box_sw, box_sh, box_sa]: box.draw(screen)
                        
                    elif s["type"] == "circ":
                        if not box_sx.is_active: box_sx.value = f"{s['x']:.1f}"
                        if not box_sy.is_active: box_sy.value = f"{s['y']:.1f}"
                        if not box_sr.is_active: box_sr.value = f"{s['radius']:.1f}"
                        for box in [box_sx, box_sy, box_sr]: box.draw(screen)
                        
                    if current_phys == "dynamic":
                        box_sm.label = "Mass (lbs)"
                        if not box_sm.is_active: box_sm.value = f"{s.get('mass', 1.0):.1f}"
                        box_sm.draw(screen)
                    elif current_phys == "loader":
                        box_sm.label = "Supply"
                        if not box_sm.is_active: box_sm.value = f"{loader_supply(s)}"
                        box_sm.draw(screen)

                    if current_phys == "passthrough":
                        if not box_sf.is_active: box_sf.value = f"{s.get('friction', 0.5):.2f}"
                        if not box_se.is_active: box_se.value = f"{s.get('elasticity', 0.0):.2f}"
                        box_sf.draw(screen)
                        box_se.draw(screen)

                    if current_phys == "static":
                        btn_phys_toggle.default_color = RED
                        btn_phys_toggle.text = "STATIC (WALL)"
                    elif current_phys == "passthrough":
                        btn_phys_toggle.default_color = CYAN
                        btn_phys_toggle.text = "PASSTHROUGH"
                        
                        # Only update and draw the layer toggle if it's passthrough
                        is_over = s.get("is_overpass", False)
                        btn_layer_toggle.default_color = (139,108,92) if is_over else (106,74,58)
                        btn_layer_toggle.text = "HIGH (OVER)" if is_over else "LOW (GROUND)"
                        draw_small("Layer Height", btn_layer_toggle.screen_rect.x, btn_layer_toggle.screen_rect.y - 16, LIGHT_GRAY)
                        btn_layer_toggle.draw(screen)
                        
                    elif current_phys == "dynamic":
                        btn_phys_toggle.default_color = GREEN
                        btn_phys_toggle.text = "DYNAMIC (BALL)"
                    elif current_phys == "goal":
                        btn_phys_toggle.default_color = (110, 80, 160)
                        btn_phys_toggle.text = "GOAL (ZONE)"
                        mode = goal_score_from(s)
                        btn_layer_toggle.default_color = (110, 80, 160)
                        btn_layer_toggle.text = {"back": "BACK", "front": "FRONT", "both": "BOTH"}[mode]
                        draw_small("Score From", btn_layer_toggle.screen_rect.x, btn_layer_toggle.screen_rect.y - 16, LIGHT_GRAY)
                        btn_layer_toggle.draw(screen)
                    elif current_phys == "toggle":
                        btn_phys_toggle.default_color = (150, 110, 60)
                        btn_phys_toggle.text = "TOGGLE (ZONE)"
                    elif current_phys == "loader":
                        btn_phys_toggle.default_color = (60, 130, 140)
                        btn_phys_toggle.text = "LOADER (ZONE)"

                    draw_small("Physics Mode", btn_phys_toggle.screen_rect.x, btn_phys_toggle.screen_rect.y - 16, LIGHT_GRAY)
                    btn_phys_toggle.draw(screen)

                    draw_small("Color Palette", color_button_rects[0].x, color_button_rects[0].y - 20, YELLOW)
                    for i, rect in enumerate(color_button_rects):
                        pygame.draw.rect(screen, COLOR_PALETTE[i], rect, border_radius=4)
                        if s["color"] == COLOR_PALETTE[i]:
                            pygame.draw.rect(screen, WHITE, rect, 2, border_radius=4)

                else:
                    draw_small("No shape selected", FIELD_PIXELS + 20, shape_panel_y + 25, LIGHT_GRAY)

                # Global teleop diagnostics metrics dashboard tracking
                draw_small("Robot's Starting Pose:", box_rx.screen_rect.x, box_rx.screen_rect.y - 35, YELLOW)
                rx, ry, ra = bot.start_pose
                # Update Robot values dynamically
                if not box_rx.is_active: box_rx.value = f"{rx:.1f}"
                if not box_ry.is_active: box_ry.value = f"{ry:.1f}"
                if not box_ra.is_active: box_ra.value = f"{ra:.1f}"
                if not box_ba.is_active: box_ba.value = f"{blocker.start_angle:.1f}"
                if not box_rlen.is_active: box_rlen.value = f"{bot.length:.1f}"
                if not box_rwid.is_active: box_rwid.value = f"{bot.track_width:.1f}"
                for element in edit_robot_ui:
                    element.draw(screen)       

        # Pose/ Odom footer
        info_y = WINDOW_HEIGHT - 90
        draw_text("Pose (Field)", FIELD_PIXELS + 20, info_y, LIGHT_GRAY)
        draw_small(f"x={bot.x:.1f} in", FIELD_PIXELS + 20, info_y + 20, LIGHT_GRAY)
        draw_small(f"y={bot.y:.1f} in", FIELD_PIXELS + 20, info_y + 40, LIGHT_GRAY)
        draw_small(f"θ={bot.angle%360:.1f}°", FIELD_PIXELS + 20, info_y + 60, LIGHT_GRAY)
        
        ox, oy = bot.get_odom_pose()
        draw_text("Pose (Odom)", FIELD_PIXELS + 160, info_y, LIGHT_GRAY)
        draw_small(f"x={ox:.1f}", FIELD_PIXELS + 160, info_y + 20, LIGHT_GRAY)
        draw_small(f"y={oy:.1f}", FIELD_PIXELS + 160, info_y + 40, LIGHT_GRAY)
    
        if m_fx != -1:
            mxo, myo = m_fx - bot.odom_origin_x, m_fy - bot.odom_origin_y
            draw_small(f"Cursor Odom: {mxo:.1f}, {myo:.1f}", FIELD_PIXELS + 160, info_y + 60, LIGHT_GRAY)

    #Semi-transparent overlay when Paused (pressed "Esc")
    if sim.paused:
        #Spanning across the entire screen
        overlay = pygame.Surface((WINDOW_WIDTH, WINDOW_HEIGHT), pygame.SRCALPHA) #Each pixel's opacity acts independently, rather than everything having the same opacity
        #Overlay over the whole screen rather than replacing it (visual effect)
        overlay.fill((128, 128, 128, 150)) # Can be changed. (R, G, B, Opacity) 255 being maxed, 0 being completely see-through.
        screen.blit(overlay, (0, 0))

        #Main pause box (Modal)
        if sim.paused_sub_menu == "main":
            pygame.draw.rect(screen, (35, 35, 45), pause_modal_rect, border_radius=12)
            pygame.draw.rect(screen, YELLOW, pause_modal_rect, 2, border_radius=12) 
            draw_text("GAME PAUSED", pause_modal_rect.x + 85, pause_modal_rect.y + 20, YELLOW)

            #Update display for different screens
            if sim.current_mode == "drive" or sim.current_mode == "edit":
                btn_pause_studio.text = "Robot Design Studio"
            elif sim.current_mode == "studio":
                btn_pause_studio.text = "Return to Drive mode"

            #Loop through and render everything
            for element in pause_ui:
                element.draw(screen)   

        elif sim.paused_sub_menu == "maps":
            pygame.draw.rect(screen, (35, 35, 45), maps_modal_rect, border_radius=12)
            pygame.draw.rect(screen, YELLOW, maps_modal_rect, 2, border_radius=12)
            draw_text("LOAD FIELD", maps_modal_rect.x + 160, maps_modal_rect.y + 20, YELLOW)
            maps_list.draw(screen)
            draw_list_scrollbar(maps_list)
            for element in maps_ui:
                element.draw(screen)

        elif sim.paused_sub_menu == "controls":
            draw_controls_screen()

        elif sim.paused_sub_menu == "settings":
            draw_settings_page()

    draw_confirm_dialog()
    draw_rename_dialog()
    draw_code_dialog()
    draw_toast()
    pygame.display.flip()
# =====================================================================
# 6. ACTION INTERACTION ROUTINES (UI Click & Inputs Handler)
# =====================================================================
def handle_ui_click(mx, my):
    if sim.current_mode == "edit":
        if sim.current_page == "edit 1":
            # Drop textboxes selection processing checks blocks
            if sim.selected_shape_idx is not None:
                s = sim.shapes[sim.selected_shape_idx]               
                for i, rect in enumerate(color_button_rects):
                    if rect.collidepoint(mx, my): s["color"] = COLOR_PALETTE[i]; save_field_data(); return


# =====================================================================
# 7. AUTONOMOUS COMMAND EXECUTORS (Hardcoded Sequential Layer)
# =====================================================================
def drive_inches(length, velo):
    speed = (velo / 100.0) * bot.base_max_speed
    target, moved, direction = abs(length), 0.0, (1 if length > 0 else -1)
    while moved < target:
        dt = clock.tick(60) / 1000.0
        step = min(speed * dt, target - moved)
        moved += step
        rad = math.radians(bot.angle)
        bot.x += direction * step * math.cos(rad)
        bot.y += direction * step * math.sin(rad)
        bot.x = max(bot.length / 2, min(FIELD_INCHES - bot.length / 2, bot.x))
        bot.y = max(bot.track_width / 2, min(FIELD_INCHES - bot.track_width / 2, bot.y))
        for event in pygame.event.get():
            if event.type == pygame.QUIT: pygame.quit(); raise SystemExit
        draw_everything()

def turn_degrees(side, deg, velo):
    max_speed = (velo / 100.0) * bot.base_max_speed
    direction, target, turned = (1 if side == 'l' else -1), abs(deg), 0.0
    while turned < target:
        dt = clock.tick(60) / 1000.0
        omega = (direction * max_speed - (-direction * max_speed)) / bot.track_width
        delta_deg = math.degrees(omega * dt)
        if turned + abs(delta_deg) > target: delta_deg = math.copysign(target - turned, delta_deg)
        bot.angle += delta_deg
        turned += abs(delta_deg)
        for event in pygame.event.get():
            if event.type == pygame.QUIT: pygame.quit(); raise SystemExit
        draw_everything()

def autonomous():
    for _ in range(4):
        drive_inches(24, 40) #Drive 24 inches at 40% speed
        turn_degrees('r', 90, 40) #Turn right 90 degrees at 40% speed
        
    turn_degrees('l',720,50) #Celebration spin!

# =====================================================================
# 8. MAIN RUNTIME LOOP
# =====================================================================
joystick = None
if pygame.joystick.get_count() > 0:
    joystick = pygame.joystick.Joystick(0); joystick.init()
    
create_field_boundaries() #Create physical boundaries around fields using PyMunk
# First launch: nothing has been saved yet, so open on the easy practice map
# instead of an empty field. After this, custom_field.txt exists and the user's
# own field is what loads.
if not sim.shapes and not os.path.exists(FIELD_FILE):
    load_field_entry(PRACTICE_MAPS[0])
sync_custom_obstacles_to_physics()

running = True
while running:
    dt = clock.tick(60) / 1000.0

    for event in pygame.event.get():
        # An open rename pop-up swallows all input until it's saved or cancelled
        if sim.rename_action is not None and event.type != pygame.QUIT:
            handle_rename_event(event)
            continue

        # Same for the Share / Import code pop-ups
        if sim.code_dialog is not None and event.type != pygame.QUIT:
            handle_code_dialog_event(event)
            continue

        # An open confirm pop-up swallows all input until answered
        if sim.confirm_action is not None and event.type != pygame.QUIT:
            handle_confirm_event(event)
            continue

        if event.type == pygame.QUIT: running = False

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            mx, my = event.pos
            #Handling clicks when the game is paused
            if sim.paused:
                if sim.paused_sub_menu == "main":
                    #Letting the objects (ui.py) handle their own clicks
                    for element in pause_ui:
                        if element.handle_event(event, mx, my):
                            break

                elif sim.paused_sub_menu == "maps":
                    for element in maps_ui:
                        if element.handle_event(event, mx, my):
                            break
                    else:
                        # Only clicks inside the list reach it, so rows scrolled
                        # out of sight can't be pressed from outside it
                        if maps_list.screen_rect.collidepoint(mx, my):
                            maps_list.handle_event(event, mx, my)

                elif sim.paused_sub_menu == "controls":
                    btn_controls_back.handle_event(event, mx, my)

                elif sim.paused_sub_menu == "settings":
                    for element in settings_ui:
                        if element.handle_event(event, mx, my):
                            break
                    else:
                        if settings_list.screen_rect.collidepoint(mx, my):
                            settings_list.handle_event(event, mx, my)
            #Handling clicks when the game is NOT paused
            elif mx >= FIELD_PIXELS: 
                handled = False

                for element in global_nav_ui: #CHeck gobal variables first 
                    if element.handle_event(event, mx, my):
                        handled = True

                if sim.current_mode == "drive":
                    handled = speed_slider.handle_event(event, mx, my) or turn_slider.handle_event(event, mx, my)

                    if not handled:
                        for element in drive_ui:
                            if element.handle_event(event, mx, my):
                                handled = True

                elif sim.current_mode == "edit" and sim.current_page == "edit 1":
                    handled = shape_dropdown.handle_event(event, mx, my) or blocker_diff_dropdown_edit.handle_event(event, mx, my)

                    if not handled:
                        for element in edit_buttons_ui + edit_inspector_ui + edit_shape_txt + edit_robot_ui + [btn_blocker_edit]:
                            if element.handle_event(event, mx, my):
                                handled = True

                elif sim.current_mode == "studio" and sim.current_page == "studio 1":
                    for element in studio_1_ui:
                        if element.handle_event(event, mx, my):
                            handled = True

                elif sim.current_mode == "studio" and sim.current_page == "studio 2":
                    elements = studio_2_outtake_ui + studio_2_intake_ui + studio_2_delay_ui
                    for element in elements:
                        if element.handle_event(event, mx, my):
                            handled = True

                if not handled: #Run old function if not detected
                    handle_ui_click(mx, my)

            elif sim.current_mode == "edit":
                if sim.current_page == "edit 1":
                    fake_click = pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=(-100, -100), button=1)
                    for element in edit_shape_txt + edit_robot_ui:
                        element.handle_event(fake_click, -100, -100)
                # Defend ring resize handle - checked before the flag so it
                # still wins if a tiny ring pulls the two close together.
                if blocker.enabled and blocker.style == "defend":
                    rhx, rhy = defend_handle_pixel()
                    if (mx - rhx) ** 2 + (my - rhy) ** 2 <= 10 * 10:
                        sim.dragging_defend_radius = True
                        continue

                # Home point drag focus - only clickable in Defend, since
                # that's the only style that reads home_x/home_y at all.
                # Checked before the blocker's own body so the flag marker
                # (which sits well away from the blocker most of the time)
                # doesn't get shadowed by a wider blocker hitbox.
                hdx, hdy = mx - blocker.home_x * SCALE, my - (FIELD_PIXELS - blocker.home_y * SCALE)
                h_radius = 18
                if blocker.enabled and blocker.style == "defend" and hdx*hdx + hdy*hdy <= h_radius*h_radius:
                    sim.dragging_home_point = True
                    sim.home_drag_offset_x = (mx / SCALE) - blocker.home_x
                    sim.home_drag_offset_y = ((FIELD_PIXELS - my) / SCALE) - blocker.home_y
                    continue

                # Check blocker drag focus first - only draggable while
                # actually placed on the field (matches bot's own pattern,
                # just gated on blocker.enabled too since an off-field
                # blocker has nothing sensible to click on)
                bdx, bdy = mx - blocker.x * SCALE, my - (FIELD_PIXELS - blocker.y * SCALE)
                b_radius = max(blocker.length, blocker.track_width) * SCALE / 2 + 10
                if blocker.enabled and bdx*bdx + bdy*bdy <= b_radius*b_radius:
                    sim.dragging_blocker = True
                    sim.blocker_drag_offset_x = (mx / SCALE) - blocker.x
                    sim.blocker_drag_offset_y = ((FIELD_PIXELS - my) / SCALE) - blocker.y
                    continue

                # Check robot drag focus
                dx, dy = mx - bot.x * SCALE, my - (FIELD_PIXELS - bot.y * SCALE)
                r_radius = max(bot.length, bot.track_width) * SCALE / 2 + 10
                if dx*dx + dy*dy <= r_radius*r_radius:
                    sim.dragging_robot = True
                    sim.robot_drag_offset_x = (mx / SCALE) - bot.x
                    sim.robot_drag_offset_y = ((FIELD_PIXELS - my) / SCALE) - bot.y
                else:
                    m_fx, m_fy = mx / SCALE, (FIELD_PIXELS - my) / SCALE
                    if sim.selected_shape_idx is not None and 0 <= sim.selected_shape_idx < len(sim.shapes):
                        sel_s = sim.shapes[sim.selected_shape_idx]
                        #getting cords for the white dot/ resizing dot on top right of rectangle or right side of circle
                        if sel_s["type"] == "rect":
                            w_px_x = (sel_s["x"] + sel_s["w"]) * SCALE
                            w_px_y = FIELD_PIXELS - ((sel_s["y"] + sel_s["h"]) * SCALE)
                        else:
                            w_px_x = (sel_s["x"] + sel_s["radius"]) * SCALE
                            w_px_y = FIELD_PIXELS - (sel_s["y"] * SCALE)

                        dis_sq = (mx - w_px_x)**2 + (my - w_px_y)**2 #Squared dist of click from white dot
                        if dis_sq <= 10**2: #If within a 10px range
                            sim.resizing_shape = True
                            continue

                    hit_idx = shape_index_at(m_fx, m_fy)

                    # Clicking one of the multi-selected shapes grabs the
                    # whole group; clicking anywhere else drops the group.
                    if sim.multi_selected:
                        if hit_idx in sim.multi_selected:
                            sim.dragging_group = True
                            sim.group_anchor = (m_fx, m_fy)
                            sim.group_origins = {i: (sim.shapes[i]["x"], sim.shapes[i]["y"]) for i in sim.multi_selected}
                            continue
                        sim.multi_selected = []

                    sim.selected_shape_idx = hit_idx

                    # Empty spot on the field - start a selection box. Kept
                    # to the field area so clicking the sidebar can't start one.
                    if hit_idx is None and mx < FIELD_PIXELS and my < FIELD_PIXELS:
                        sim.marquee_start = (m_fx, m_fy)
                        sim.marquee_end = (m_fx, m_fy)
                    if sim.selected_shape_idx is not None:
                        s = sim.shapes[sim.selected_shape_idx]
                        sim.drag_offset_x = m_fx - (s["x"] + s["w"]/2 if s["type"]=="rect" else s["x"])
                        sim.drag_offset_y = m_fy - (s["y"] + s["h"]/2 if s["type"]=="rect" else s["y"])
                        sim.dragging_shape = True

        elif event.type == pygame.MOUSEWHEEL:
            if sim.paused and sim.paused_sub_menu == "settings":
                mx, my = pygame.mouse.get_pos()
                settings_list.handle_event(event, mx, my)
            elif sim.paused and sim.paused_sub_menu == "maps":
                mx, my = pygame.mouse.get_pos()
                maps_list.handle_event(event, mx, my)

        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            mx, my = event.pos
            if sim.current_mode == "edit":
                if sim.dragging_robot: sim.dragging_robot = False; bot.start_pose = (bot.x, bot.y, bot.angle); save_field_data()
                elif sim.dragging_defend_radius:
                    sim.dragging_defend_radius = False
                    save_field_data()
                elif sim.dragging_home_point:
                    sim.dragging_home_point = False
                    save_field_data()
                elif sim.dragging_blocker:
                    sim.dragging_blocker = False
                    blocker.start_x, blocker.start_y = blocker.x, blocker.y
                    save_field_data()
                elif sim.marquee_start is not None:
                    x1, y1 = sim.marquee_start
                    x2, y2 = sim.marquee_end
                    sim.marquee_start = sim.marquee_end = None
                    # A barely-moved box is just a click on empty field
                    # (selection already cleared on mouse down).
                    if abs(x2 - x1) * SCALE >= 4 or abs(y2 - y1) * SCALE >= 4:
                        hits = shapes_touching_box(x1, y1, x2, y2)
                        if len(hits) == 1:
                            # One shape caught - treat as a normal selection so
                            # the sidebar boxes still show its values.
                            sim.selected_shape_idx = hits[0]
                        else:
                            sim.multi_selected = hits
                elif sim.dragging_group:
                    sim.dragging_group = False
                    save_field_data()
                elif sim.dragging_shape: sim.dragging_shape = False; save_field_data()
                elif sim.resizing_shape: sim.resizing_shape = False; save_field_data()
            elif sim.current_mode == "drive":
                speed_slider.handle_event(event, mx, my)
                turn_slider.handle_event(event, mx, my)
                
        elif event.type == pygame.MOUSEMOTION:
            mx, my = event.pos
            if sim.current_mode == "drive":
                speed_slider.handle_event(event, mx, my)
                turn_slider.handle_event(event, mx, my)

            elif sim.current_mode == "edit":
                m_fx, m_fy = mx / SCALE, (FIELD_PIXELS - my) / SCALE

                if sim.resizing_shape and sim.selected_shape_idx is not None:
                    s = sim.shapes[sim.selected_shape_idx]
                    if s["type"] == "rect":
                        new_w = m_fx - s["x"]
                        new_h = m_fy - s["y"]
                        s["w"] = max(1.0, new_w)
                        s["h"] = max(1.0, new_h)
                    elif s["type"] == "circ":
                        new_r = m_fx - s["x"]
                        s["radius"] = max(1.0, new_r)

                elif sim.dragging_defend_radius:
                    # Radius is just how far the mouse is from the flag.
                    # set_defend_radius() clamps to the min/max range.
                    blocker.set_defend_radius(math.hypot(m_fx - blocker.home_x, m_fy - blocker.home_y))
                elif sim.dragging_home_point:
                    # No physics body to sync here - home_x/home_y is just a
                    # target coordinate the Defend style reads, not a real
                    # object on the field. set_home_point() also clamps to
                    # the field bounds, so no manual max/min needed like the
                    # blocker's own drag does.
                    blocker.set_home_point(m_fx - sim.home_drag_offset_x, m_fy - sim.home_drag_offset_y)
                elif sim.dragging_blocker:
                    blocker.x = m_fx - sim.blocker_drag_offset_x
                    blocker.y = m_fy - sim.blocker_drag_offset_y
                    #Bring the physics (backend) body while dragging - same
                    #pattern as bot's own drag right below
                    blocker.body.position = (blocker.x * SCALE, blocker.y * SCALE)
                elif sim.dragging_robot:
                    bot.x = m_fx - sim.robot_drag_offset_x
                    bot.y = m_fy - sim.robot_drag_offset_y
                    #Bring the physics (backend) body while dragging
                    bot.body.position = (bot.x * SCALE, bot.y * SCALE)
                elif sim.marquee_start is not None:
                    sim.marquee_end = (m_fx, m_fy)
                elif sim.dragging_group:
                    # Every shape moves by the same amount the mouse moved
                    # since the click, so the group keeps its layout.
                    gdx = m_fx - sim.group_anchor[0]
                    gdy = m_fy - sim.group_anchor[1]
                    for i, (ox, oy) in sim.group_origins.items():
                        sim.shapes[i]["x"] = ox + gdx
                        sim.shapes[i]["y"] = oy + gdy
                elif sim.dragging_shape and sim.selected_shape_idx is not None:
                    s = sim.shapes[sim.selected_shape_idx]
                    if s["type"] == "rect":
                        s["x"] = (m_fx - sim.drag_offset_x) - s["w"]/2
                        s["y"] = (m_fy - sim.drag_offset_y) - s["h"]/2
                    else:
                        s["x"] = m_fx - sim.drag_offset_x
                        s["y"] = m_fy - sim.drag_offset_y

        elif event.type == pygame.KEYDOWN:
            mx, my = pygame.mouse.get_pos()

            if sim.current_mode == "studio" and sim.current_page == "studio 1":
                for element in studio_1_ui:
                    element.handle_event(event, mx, my)
            elif sim.current_mode == "studio" and sim.current_page == "studio 2":
                elements = studio_2_outtake_ui + studio_2_intake_ui + studio_2_delay_ui
                for element in elements:
                    element.handle_event(event, mx, my)
            elif sim.current_mode == "edit" and sim.current_page == "edit 1":
                for element in edit_shape_txt + edit_robot_ui:
                    element.handle_event(event, mx, my)

            # Global Pause Toggle (ESC Key)
            if event.key == pygame.K_ESCAPE:
                sim.active_textbox = None
                if sim.remapping_key is not None or sim.remapping_pad is not None:
                    # Esc while waiting for a key or button only cancels the rebind
                    sim.remapping_key = None
                    sim.remapping_pad = None
                elif sim.paused and sim.paused_sub_menu in ("settings", "maps", "controls"):
                    sim.paused_sub_menu = "main"
                else:
                    sim.paused = not sim.paused
                    sim.paused_sub_menu = "main"
            elif sim.remapping_key is not None:
                    try_rebind(event.key)
            elif sim.remapping_pad is not None:
                    pass    # waiting for a controller button, so other keys do nothing
            elif sim.current_mode == "edit" and event.key == pygame.K_a and (event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)) and not gesture_in_progress():
                select_all_shapes()
            elif sim.current_mode == "edit" and event.key == pygame.K_z and (event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)):
                # Ctrl+Shift+Z is redo too, same as most editors
                if event.mod & pygame.KMOD_SHIFT:
                    redo_shape_change()
                else:
                    undo_shape_change()
            elif sim.current_mode == "edit" and event.key == pygame.K_y and (event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)):
                redo_shape_change()
            elif sim.current_mode == "edit" and event.key == pygame.K_d and (event.mod & (pygame.KMOD_CTRL | pygame.KMOD_META)) and not gesture_in_progress():
                if not duplicate_selected_shapes():
                    show_toast("Select a shape to duplicate first")
            elif (sim.current_mode == "edit" and not gesture_in_progress()
                    and (sim.selected_shape_idx is not None or sim.multi_selected)
                    and event.key in (pygame.K_LEFT, pygame.K_RIGHT, pygame.K_UP, pygame.K_DOWN)):
                # Arrow keys nudge 1 in, Shift + arrow nudges one grid cell.
                # Up is +y here, same as the field (y grows upward).
                step = NUDGE_BIG_STEP_IN if event.mod & pygame.KMOD_SHIFT else NUDGE_STEP_IN
                nudge_selected_shapes(
                    step * ((event.key == pygame.K_RIGHT) - (event.key == pygame.K_LEFT)),
                    step * ((event.key == pygame.K_UP) - (event.key == pygame.K_DOWN)))
            elif sim.current_mode == "edit" and sim.multi_selected and event.key == pygame.K_r and not gesture_in_progress():
                # R turns the group 15 degrees counter-clockwise, Shift+R the other way
                rotate_selected_group(-GROUP_ROTATE_STEP_DEG if event.mod & pygame.KMOD_SHIFT else GROUP_ROTATE_STEP_DEG)
            elif sim.current_mode == "drive" and not sim.paused and event.key == pygame.K_v:
                cycle_debug_view()
            elif sim.current_mode == "drive" and not sim.paused and event.key == pygame.K_n:
                cycle_nav_mode()
            elif sim.current_mode == "edit" and (sim.selected_shape_idx is not None or sim.multi_selected) and event.key == pygame.K_BACKSPACE:
                is_typing = False
                if sim.current_page == "edit 1":
                    for box in edit_shape_txt + edit_robot_ui:
                        if getattr(box, "is_active", False):
                            is_typing = True
                            break
                            
                if not is_typing:
                    delete_selected_shapes()

            # The human player feeding a piece, whichever intake mode is on
            elif (sim.current_mode == "drive" and not sim.paused
                    and event.key == sim.settings["keybinds"]["load_piece"]):
                load_piece()

            # Toggle mode intake switching
            elif sim.current_mode == "drive" and not sim.paused and sim.settings["intake_control_mode"] == "toggle":
                if event.key == sim.settings["keybinds"]["intake_in"]:
                    bot.intake_state = "off" if bot.intake_state == "in" else "in"
                elif event.key == sim.settings["keybinds"]["intake_out"]:
                    bot.intake_state = "off" if bot.intake_state == "out" else "out"
                elif event.key == sim.settings["keybinds"]["outtake_score"]:
                    bot.outtake_state = "off" if bot.outtake_state == "out" else "out"
        elif event.type == pygame.JOYBUTTONDOWN and sim.remapping_pad is not None:
            # Settings page is waiting for a button: the next press from the
            # plugged-in controller becomes the new binding
            if joystick is not None and event.instance_id == joystick.get_instance_id():
                try_rebind_pad(event.button)
        elif (event.type == pygame.JOYBUTTONDOWN and sim.current_mode == "drive" and not sim.paused
                and sim.settings["input_mode"] == "controller"):
            # Gamepad version of the key presses above: feed a piece, and in
            # toggle mode flip the intake or outtake on and off
            if event.button == GAMEPAD["load_piece"]:
                load_piece()
            elif sim.settings["intake_control_mode"] == "toggle":
                if event.button == GAMEPAD["intake_in"]:
                    bot.intake_state = "off" if bot.intake_state == "in" else "in"
                elif event.button == GAMEPAD["intake_out"]:
                    bot.intake_state = "off" if bot.intake_state == "out" else "out"
                elif event.button == GAMEPAD["outtake_score"]:
                    bot.outtake_state = "off" if bot.outtake_state == "out" else "out"
        elif event.type == pygame.JOYDEVICEADDED and joystick is None:
            joystick = pygame.joystick.Joystick(event.device_index); joystick.init()
        elif event.type == pygame.JOYDEVICEREMOVED and joystick is not None and event.instance_id == joystick.get_instance_id():
            joystick = None
            sim.remapping_pad = None
            if sim.settings["input_mode"] == "controller":
                show_toast("Controller unplugged")

    track_shape_undo()

    # Teleop update context loop checks
    if sim.current_mode == "drive" and not sim.paused:
        if sim.auton_mode and not sim.auton_running:
            sim.auton_running = True; sim.auton_mode = False
            autonomous()
            sim.auton_running = False
        if not sim.auton_running:
            update_match_clock(dt)
            if match_phase != "over":
                update_toggles()
            if match_phase == "over":
                # Time's up: no more driving or scoring, the robot just coasts to a stop
                l_speed, r_speed = 0.0, 0.0
                slew_reset()
                bot.intake_state = bot.outtake_state = "off"
            else:
                l_speed, r_speed = get_inputs(dt)
            update_physics(l_speed, r_speed, dt)

    draw_everything()

pygame.quit()
