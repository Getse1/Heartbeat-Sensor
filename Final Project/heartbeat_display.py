#!/usr/bin/env python3
"""
Heartbeat Sensor - laptop display (EE 105 final project)

One window, two panels:
  left:  a Call of Duty style radar
           red blips    = people the radar sees (unknown contacts)
           blue blips   = people the radar sees who are carrying a squad beacon (friendlies)
           blue dashed ring = a squad beacon we can hear but the radar can't see
                              (behind you, out of view, or behind a thick wall)
  right: the operator's live pulse waveform and heart rate (BPM)

HOW TO RUN
  1. Install the two libraries once:
         pip install pygame pyserial
  2. Try it with fake data (no boards needed):
         python heartbeat_display.py --demo
  3. Find your boards' port names:
         python heartbeat_display.py --list
  4. Run with the real boards (use your own port names):
         Windows: python heartbeat_display.py --radar COM5 --heart COM6
         Mac:     python heartbeat_display.py --radar /dev/cu.usbmodem1101 --heart /dev/cu.usbmodem1201
     You can pass only one, e.g. just --heart while the radar part hasn't arrived.
     Close the Arduino Serial Monitor first: only one program can use a port at a time.
  5. Optional: add  --log data.csv  to save every reading for your test results.

WHAT THE ARDUINOS MUST PRINT (one line each, ending with Serial.println)
  Radar board with an LD2410 (distance only), once per radar frame:   D,state,distance
      state 0 = nobody, 1 = moving, 2 = still, 3 = both; distance in meters, e.g.   D,1,2.35
      Shown as an arc at that distance, because the LD2410 can't tell direction.
  Radar board with an LD2450 (x/y positions), once per radar frame:   R,x1,y1,x2,y2,x3,y3
      x = meters left (-) / right (+) of the sensor, y = meters straight ahead.
      Send 0,0 for an empty slot, e.g.   R,-0.8,2.4,0,0,0,0
  Radar board, each time it hears a squad beacon:   F,name,rssi,bpm
      e.g.   F,SQUAD-2,-67,0     (rssi in dBm; bpm = 0 if the beacon doesn't send one)
  Heart board, once per sample:        H,raw,filtered,bpm
      e.g.   H,512,23.5,72     (send bpm = 0 while there is no valid reading)
  Any other lines (debug prints) are ignored.
  All boards must use Serial.begin(115200).

CALIBRATING BLUETOOTH DISTANCE
  Hold a beacon exactly 1 m from the scanner, read its dBm in the FRIENDLIES list,
  and put that number in RSSI_AT_1M below. Then check at 3 m: if the shown distance
  is too short, raise PATH_LOSS_N a little (indoors it's usually 2.0 to 3.0).

KEYS:  Esc or Q to quit.   B switches the LD2410 contact between a dot and a band.
"""

import argparse
import math
import queue
import random
import sys
import threading
import time
from collections import deque

import pygame

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# ----------------------------- settings you can tweak -----------------------------
WIDTH, HEIGHT = 1100, 620
BAUD = 115200
RADAR_RANGE_M = 6.0      # outer ring of the radar, in meters
FOV_DEG = 120            # radar's field of view (LD2450 is about 120 degrees)
PULSE_PERIOD_S = 1.6     # how often the "ping" sweeps outward
HOLD_S = 0.8             # keep a blip this long after the radar loses it, so it doesn't flicker
CONFIRM_S = 0.3          # ghost filter: a new blip must be tracked this long before it's shown.
                         # Short dropouts (under HOLD_S) don't reset it. Raise if ghosts appear,
                         # lower if real people take too long to show up. 0 = off.
MAX_JUMP_M = 0.8         # a blip within this distance of where a person was counts as the same person
MERGE_M = 1.0            # two people closer than this can blur into one radar blip. When a person's
MERGE_HOLD_S = 4.0       # blip vanishes next to someone else's, keep showing them (up to MERGE_HOLD_S)
                         # so they don't vanish, and pick them back up the moment they step apart
NO_DATA_S = 2.0          # show "no data" after this many seconds of silence
WAVE_SAMPLES = 300       # how many heart samples fit across the waveform plot

# Bluetooth (squad beacons)
# Calibrated 2026-12-03 with calibrate.py (calib_2026-12-03.csv: SQUAD-2, 0.5-5.7 m, typical error 0.58 m).
# Only valid with the beacon worn and the scanner placed as in that recording: re-run calibrate.py if either changes.
RSSI_AT_1M = -73         # signal strength (dBm) of a beacon 1 m away (was -59, uncalibrated)
PATH_LOSS_N = 1.1        # how fast the signal fades with distance (was 2.2; measured indoors, 1-1.5 is normal)
RSSI_SMOOTH = 0.25       # 0..1, lower = smoother but slower to react
BEACON_TIMEOUT_S = 3.0   # forget a beacon we haven't heard from for this long
MATCH_TOL_M = 1.3        # a radar blip counts as a friendly if its distance is this close to a beacon's (was 1.2)
FRIEND_HOLD_S = 1.0      # once a blip is a friendly, keep it blue this many seconds after its last good
                         # beacon match before it can turn red (covers Bluetooth gaps and RSSI noise)
FOLLOW_M = 0.8           # while holding, follow the friendly to the nearest blip within this distance
                         # of where it was last frame (stops it jumping to a stranger across the room)

DEMO_RADAR = "LD2410"    # which radar --demo pretends to be: "LD2410" (distance only) or "LD2450" (x/y)
RANGE_AS_DOT = True      # LD2410: draw the contact as a dot straight ahead (True) or as a band (False).
                         # The LD2410 measures distance only, so the dot's left/right position is
                         # an assumption (the scanner points at the person). Press B to switch live.

BG = (8, 12, 10)
WEDGE = (12, 26, 18)
GRID = (40, 110, 65)
GRID_DIM = (22, 55, 34)
GREEN = (90, 255, 150)
RED = (255, 60, 50)
FRIEND = (70, 185, 255)
TEXT = (215, 232, 220)
MUTED = (115, 145, 125)
PANEL = (14, 20, 17)


def lerp(c1, c2, t):
    """Blend two colors. t=0 gives c1, t=1 gives c2."""
    t = max(0.0, min(1.0, t))
    return tuple(int(a + (b - a) * t) for a, b in zip(c1, c2))


def rssi_to_m(rssi):
    """Turn Bluetooth signal strength (dBm) into a rough distance in meters (log-distance path loss)."""
    return 10 ** ((RSSI_AT_1M - rssi) / (10 * PATH_LOSS_N))


# ----------------------------- reading the Arduinos -----------------------------
def serial_reader(port, out_q):
    """Runs in the background: reads lines from one board and hands them to the main loop.
    Reconnects automatically if the board is unplugged."""
    while True:
        try:
            with serial.Serial(port, BAUD, timeout=1) as ser:
                out_q.put(("status", port, "connected"))
                while True:
                    raw = ser.readline()
                    if raw:
                        out_q.put(("line", port, raw.decode("ascii", errors="ignore").strip()))
        except Exception as e:  # wrong port name, port busy, board unplugged...
            out_q.put(("status", port, f"error: {e}"))
            time.sleep(2)


class State:
    """Everything the screen needs to draw."""

    def __init__(self):
        self.targets = []            # list of (x, y) in meters (LD2450): confirmed people, drawn on screen
        self.radar_tracks = []       # every blip being followed: {"pos", "first" seen, "seen" last}
        self.range_contact = None    # (distance m, state) from an LD2410, or None
        self.range_as_dot = RANGE_AS_DOT
        self.last_radar = None       # time of the last radar line
        self.last_target_seen = 0.0
        self.beacons = {}            # name -> {"rssi", "dist", "bpm", "last"}
        self.friend_tracks = []      # recently matched blips: {"name", "pos" (x, y), "last" match time}
        self.wave = deque(maxlen=WAVE_SAMPLES)
        self.bpm = 0.0
        self.last_heart = None       # time of the last heart line
        self.port_status = {}


def update_tracks(state, found, now):
    """Follow each person by position, not by radar slot (the LD2450 can reorder its slots).
    Each blip joins the nearest track within MAX_JUMP_M; leftovers start new tracks. A track is
    forgotten after HOLD_S without a blip, and only shown once it has lasted CONFIRM_S, so radar
    noise that flickers up for a moment never appears."""
    tracks = state.radar_tracks
    pairs = sorted((math.dist(p, t["pos"]), fi, ti)
                   for fi, p in enumerate(found) for ti, t in enumerate(tracks))
    used_f, used_t = set(), set()
    for gap, fi, ti in pairs:                     # closest pairs first, each used once
        if gap > MAX_JUMP_M:
            break
        if fi in used_f or ti in used_t:
            continue
        tracks[ti]["pos"] = found[fi]
        tracks[ti]["seen"] = now
        used_f.add(fi)
        used_t.add(ti)
    for fi, p in enumerate(found):
        if fi not in used_f:
            tracks.append({"pos": p, "first": now, "seen": now})
    def keep(t):
        missing = now - t["seen"]
        if missing <= HOLD_S:
            return True
        # probably merged with someone close by: keep a confirmed person around a while longer
        confirmed = t["seen"] - t["first"] >= CONFIRM_S
        beside = any(o is not t and o["seen"] == now and math.dist(o["pos"], t["pos"]) <= MERGE_M
                     for o in tracks)
        return confirmed and beside and missing <= MERGE_HOLD_S
    tracks[:] = [t for t in tracks if keep(t)]
    state.targets = [t["pos"] for t in tracks if now - t["first"] >= CONFIRM_S]


def parse_line(state, line, now):
    """Update the state from one line. Returns True if the line was understood."""
    parts = line.split(",")
    try:
        if parts[0] == "R":
            vals = [float(v) for v in parts[1:]]
            found = []
            for i in range(0, len(vals) - 1, 2):
                x, y = vals[i], vals[i + 1]
                if x == 0 and y == 0:
                    continue  # empty slot
                found.append((x, y))
            state.last_radar = now
            if found:
                state.last_target_seen = now
            update_tracks(state, found, now)
            return True
        if parts[0] == "D" and len(parts) >= 3:
            st = int(float(parts[1]))
            d = float(parts[2])
            state.last_radar = now
            if st > 0 and d > 0:
                state.range_contact = (d, st)
                state.last_target_seen = now
            elif now - state.last_target_seen > HOLD_S:
                state.range_contact = None
            return True
        if parts[0] == "F" and len(parts) >= 3:
            name = parts[1].strip()
            rssi = float(parts[2])
            bpm = float(parts[3]) if len(parts) >= 4 else 0.0
            if not name:
                return False
            b = state.beacons.get(name)
            if b is None or now - b["last"] > BEACON_TIMEOUT_S:
                b = {"rssi": rssi}          # new (or returning) beacon: start fresh
                state.beacons[name] = b
            else:
                b["rssi"] += RSSI_SMOOTH * (rssi - b["rssi"])   # smooth out the noise
            b["dist"] = rssi_to_m(b["rssi"])
            b["bpm"] = bpm
            b["last"] = now
            return True
        if parts[0] == "H" and len(parts) >= 4:
            state.wave.append(float(parts[2]))
            state.bpm = float(parts[3])
            state.last_heart = now
            return True
    except ValueError:
        pass  # half-received or garbled line: skip it
    return False


def active_beacons(state, now):
    """Beacons heard recently. Old ones are forgotten."""
    for name in [n for n, b in state.beacons.items() if now - b["last"] > BEACON_TIMEOUT_S]:
        del state.beacons[name]
    return state.beacons


def friend_label(name, beacons):
    """A friendly's label: its name, plus its live heart rate if its beacon sends one."""
    bpm = beacons.get(name, {}).get("bpm", 0)
    return f"{name}  {bpm:.0f} bpm" if bpm > 0 else name


def match_friends(targets, beacons):
    """Friend-or-foe: pair each beacon with the radar blip whose distance is closest to the
    beacon's estimated distance. Returns {target index: beacon name}.
    The radar can't tell people apart, so two people at similar distances can get swapped."""
    pairs = []
    for i, (x, y) in enumerate(targets):
        d = math.hypot(x, y)
        for name, b in beacons.items():
            err = abs(d - b["dist"])
            if err <= MATCH_TOL_M:
                pairs.append((err, i, name))
    pairs.sort()
    matched, used = {}, set()
    for err, i, name in pairs:          # best matches first, each blip and beacon used once
        if i in matched or name in used:
            continue
        matched[i] = name
        used.add(name)
    return matched


def hold_friends(state, contacts, beacons, now):
    """Friend-or-foe with a grace period. Each blip that matches a beacon (match_friends) is
    remembered; it then stays a friendly for FRIEND_HOLD_S seconds after its last match, even
    if RSSI noise or a Bluetooth gap makes the next frames miss. While held, it follows the
    person to the nearest blip within FOLLOW_M of where they were.
    Each beacon is on at most one blip at a time: a fresh match moves it, dropping the old hold.
    Returns {contact index: beacon name}."""
    out = match_friends(contacts, beacons)
    taken = set(out)
    tracks = state.friend_tracks                         # list of {"name", "pos", "last"}
    for i, name in out.items():                          # fresh matches: this is now the beacon's
        tracks[:] = [t for t in tracks if t["name"] != name]   # only blip, so drop any older hold
        tracks.append({"name": name, "pos": contacts[i], "last": now, "fresh": True})
    attached = set(out.values())
    keep = []
    for t in sorted(tracks, key=lambda t: -t["last"]):   # most recently confirmed pick first
        if t.pop("fresh", False):
            keep.append(t)
            continue
        if now - t["last"] > FRIEND_HOLD_S or t["name"] in attached:
            continue                                     # grace period over (or beacon already on a blip)
        keep.append(t)
        best = None
        for i, c in enumerate(contacts):
            if i in taken:
                continue
            gap = math.dist(c, t["pos"])
            if gap <= FOLLOW_M and (best is None or gap < best[0]):
                best = (gap, i)
        if best:                                         # still there: keep it blue and follow it
            i = best[1]
            out[i] = t["name"]
            taken.add(i)
            attached.add(t["name"])
            t["pos"] = contacts[i]
    state.friend_tracks = keep
    return out


# ----------------------------- fake data for testing -----------------------------
class Demo:
    """Makes up radar, beacon and heart lines in the same format the Arduinos send."""

    def __init__(self):
        self.t0 = time.time()
        self.next_radar = 0.0
        self.next_beacon = 0.0
        self.last_sample = self.t0
        self.phase = 0.0

    def lines(self, now):
        t = now - self.t0
        out = []

        # People in the room. Person 1 carries beacon SQUAD-2.
        people = [
            (2.2 * math.sin(t * 0.3), 3.6 + 1.4 * math.sin(t * 0.2)),
            (-1.2 + 0.4 * math.sin(t * 0.9), 1.8 + 0.3 * math.cos(t * 0.7)),
        ]
        walk = t % 20
        if walk > 8:  # a third person crosses the room every 20 s
            people.append((2.5 - (walk - 8) * 0.42, 5.0))
        if walk > 13:  # ...and SQUAD-2 steps back to the far side of the room for a while
            people[1] = (-2.6, 5.6)

        # Radar: ~10 frames per second.
        if now >= self.next_radar:
            self.next_radar = now + 0.1
            if DEMO_RADAR == "LD2450":
                slots = []
                for i in range(3):
                    if i < len(people):
                        x, y = people[i]
                        slots += [f"{x + random.gauss(0, 0.04):.2f}", f"{y + random.gauss(0, 0.04):.2f}"]
                    else:
                        slots += ["0", "0"]
                out.append("R," + ",".join(slots))
            else:  # LD2410: only the nearest person's distance
                d = min(math.hypot(x, y) for x, y in people)
                out.append(f"D,1,{d + random.gauss(0, 0.05):.2f}")

        # Beacons: ~5 per second each. SQUAD-4 is a teammate right behind you, out of the radar's view.
        if now >= self.next_beacon:
            self.next_beacon = now + 0.2
            beacons = {
                "SQUAD-2": math.hypot(*people[1]),
                "SQUAD-4": 1.15 + 0.15 * math.sin(t * 0.15),
            }
            for name, d in beacons.items():
                rssi = RSSI_AT_1M - 10 * PATH_LOSS_N * math.log10(d) + random.gauss(0, 3)
                out.append(f"F,{name},{rssi:.0f},0")

        # Heart: 50 samples per second of a pulse-like wave around 72 BPM.
        bpm = 72 + 4 * math.sin(t / 10)
        while self.last_sample + 0.02 <= now:
            self.last_sample += 0.02
            self.phase = (self.phase + 0.02 * bpm / 60) % 1.0
            p = self.phase
            beat = math.exp(-((p - 0.15) / 0.06) ** 2) + 0.35 * math.exp(-((p - 0.45) / 0.08) ** 2)
            filtered = 100 * beat + random.gauss(0, 2)
            raw = 500 + filtered + 30 * math.sin(self.last_sample * 0.5)
            out.append(f"H,{raw:.0f},{filtered:.1f},{bpm:.0f}")
        return out


# ----------------------------- drawing -----------------------------
def draw_radar(surf, rect, state, now, fonts):
    half = math.radians(FOV_DEG / 2)
    outer = min(rect.height - 90, (rect.width / 2 - 40) / math.sin(min(half, math.pi / 2)))
    cx = rect.centerx
    cy = rect.bottom - 40
    scale = outer / RADAR_RANGE_M                      # pixels per meter
    a_start, a_stop = math.pi / 2 - half, math.pi / 2 + half  # pygame angles: 0 = right, counter-clockwise

    def to_px(x, y):
        return int(cx + x * scale), int(cy - y * scale)

    def ring_rect(r):
        return pygame.Rect(int(cx - r), int(cy - r), int(2 * r), int(2 * r))

    # Field-of-view wedge
    steps = 40
    pts = [(cx, cy)] + [
        (cx + outer * math.cos(a_start + (a_stop - a_start) * i / steps),
         cy - outer * math.sin(a_start + (a_stop - a_start) * i / steps))
        for i in range(steps + 1)
    ]
    pygame.draw.polygon(surf, WEDGE, pts)

    # Range rings, one per meter, labeled every 2 m
    for m in range(1, int(RADAR_RANGE_M) + 1):
        r = m * scale
        major = m % 2 == 0
        pygame.draw.arc(surf, GRID if major else GRID_DIM, ring_rect(r), a_start, a_stop, 2 if major else 1)
        if major:
            lx = cx + r * math.cos(a_start) + 6
            ly = cy - r * math.sin(a_start) - 8
            surf.blit(fonts["small"].render(f"{m} m", True, MUTED), (lx, ly))

    # Edges of the field of view
    for a in (a_start, a_stop):
        pygame.draw.line(surf, GRID, (cx, cy), (cx + outer * math.cos(a), cy - outer * math.sin(a)), 1)

    # The outward "ping", like the game's sensor
    phase = (now % PULSE_PERIOD_S) / PULSE_PERIOD_S
    pr = phase * outer
    if pr > 3:
        pygame.draw.arc(surf, lerp(GREEN, WEDGE, phase), ring_rect(pr), a_start, a_stop, 3)

    radar_live = state.last_radar is not None and now - state.last_radar < NO_DATA_S
    if not radar_live:
        state.targets = []
        state.range_contact = None

    beacons = active_beacons(state, now)
    # Match beacons against every radar contact: LD2450 blips first, then the LD2410 contact (if any)
    contacts = list(state.targets)
    if state.range_contact:
        contacts.append((0.0, state.range_contact[0]))
    matched_all = hold_friends(state, contacts, beacons, now)
    matched = {i: n for i, n in matched_all.items() if i < len(state.targets)}
    range_friend = matched_all.get(len(state.targets)) if state.range_contact else None
    matched_names = set(matched_all.values())

    # Beacons we hear but the radar doesn't see: a dashed blue ring at their estimated distance
    for name, b in beacons.items():
        if name in matched_names:
            continue
        r = min(b["dist"], RADAR_RANGE_M) * scale
        segs = 24
        for k in range(0, segs, 2):
            a0 = a_start + (a_stop - a_start) * k / segs
            a1 = a_start + (a_stop - a_start) * (k + 1) / segs
            pygame.draw.arc(surf, FRIEND, ring_rect(r), a0, a1, 2)
        dist_txt = f"~{b['dist']:.1f} m" if b["dist"] <= RADAR_RANGE_M else f">{RADAR_RANGE_M:.0f} m"
        lab = fonts["small"].render(f"{name} {dist_txt}", True, FRIEND)
        lx = max(rect.x + 4, cx + r * math.cos(a_stop) - lab.get_width() - 8)  # left end of the ring
        surf.blit(lab, (lx, cy - r * math.sin(a_stop) - 10))

    # LD2410 contact: a solid arc at its distance (the radar gives no direction)
    if state.range_contact:
        d, st = state.range_contact
        r = min(d, RADAR_RANGE_M) * scale
        age = (phase - d / RADAR_RANGE_M) % 1.0
        glow = max(0.3, 1 - age * 1.3)
        color = FRIEND if range_friend else RED
        how = "moving" if st in (1, 3) else "still"
        if state.range_as_dot:
            # faint band = where they could really be; dot = straight ahead of the scanner
            pygame.draw.arc(surf, lerp(WEDGE, color, 0.18), ring_rect(r + 5), a_start, a_stop, 10)
            px, py = cx, int(cy - r)
            g = max(glow, 0.65)   # always clearly visible, brightest as the ping passes
            pygame.draw.circle(surf, lerp(WEDGE, color, g * 0.4), (px, py), 18)
            pygame.draw.circle(surf, lerp(WEDGE, color, g), (px, py), 9)
            surf.blit(fonts["small"].render(f"{d:.1f} m, {how}", True, MUTED), (px + 14, py - 8))
            if range_friend:
                name = fonts["small"].render(friend_label(range_friend, beacons), True, FRIEND)
                surf.blit(name, (px - name.get_width() // 2, py - 34))
        else:
            pygame.draw.arc(surf, lerp(WEDGE, color, glow * 0.35), ring_rect(r + 7), a_start, a_stop, 14)
            pygame.draw.arc(surf, lerp(WEDGE, color, glow), ring_rect(r + 2), a_start, a_stop, 5)
            words = f"{range_friend}  {d:.1f} m, {how}" if range_friend else f"{d:.1f} m, {how}"
            lab = fonts["small"].render(words, True, color)
            surf.blit(lab, (cx - lab.get_width() // 2, cy - r - 30))

    # Blips: brightest right after the ping passes them, then they fade
    for i, (x, y) in enumerate(state.targets):
        d = math.hypot(x, y)
        if d > RADAR_RANGE_M:
            continue
        age = (phase - d / RADAR_RANGE_M) % 1.0
        glow = max(0.25, 1 - age * 1.3)
        px, py = to_px(x, y)
        color = FRIEND if i in matched else RED
        pygame.draw.circle(surf, lerp(WEDGE, color, glow * 0.35), (px, py), 16)
        pygame.draw.circle(surf, lerp(WEDGE, color, glow), (px, py), 8)
        surf.blit(fonts["small"].render(f"{d:.1f} m", True, MUTED), (px + 14, py - 8))
        if i in matched:
            name = fonts["small"].render(friend_label(matched[i], beacons), True, FRIEND)
            surf.blit(name, (px - name.get_width() // 2, py - 34))

    # You (the sensor) at the bottom
    pygame.draw.polygon(surf, GREEN, [(cx, cy - 10), (cx - 8, cy + 6), (cx + 8, cy + 6)])

    # Title and contact count
    surf.blit(fonts["title"].render("RADAR", True, TEXT), (rect.x + 10, rect.y + 6))
    if radar_live:
        n = len(contacts)
        f = len(matched_all)
        msg = f"{n} contact{'s' if n != 1 else ''}"
        if f:
            msg += f", {f} friendly"
        color = RED if n - f > 0 else (FRIEND if n else MUTED)
    else:
        msg, color = "NO RADAR DATA", MUTED
    label = fonts["title"].render(msg, True, color)
    surf.blit(label, (rect.right - label.get_width() - 10, rect.y + 6))

    # Squad roster: every beacon we can hear
    y = rect.y + 44
    surf.blit(fonts["small"].render("FRIENDLIES", True, MUTED), (rect.x + 10, y))
    y += 22
    if not beacons:
        surf.blit(fonts["small"].render("no beacons heard", True, GRID), (rect.x + 10, y))
    for name, b in sorted(beacons.items()):
        in_view = name in matched_names
        pygame.draw.circle(surf, FRIEND if in_view else GRID, (rect.x + 16, y + 8), 5)
        line = f"{name:<9} {b['dist']:4.1f} m  {b['rssi']:4.0f} dBm  {'in view' if in_view else 'not in view'}"
        if b["bpm"] > 0:
            line += f"  {b['bpm']:.0f} bpm"
        surf.blit(fonts["small"].render(line, True, TEXT if in_view else MUTED), (rect.x + 28, y))
        y += 20


def draw_heart_icon(surf, center, size, color):
    x, y = center
    r = size * 0.3
    top = y - r * 0.3
    pygame.draw.circle(surf, color, (int(x - r), int(top)), int(r))
    pygame.draw.circle(surf, color, (int(x + r), int(top)), int(r))
    pygame.draw.polygon(surf, color, [(x - 2 * r, top), (x + 2 * r, top), (x, y + size * 0.55)])


def draw_heart(surf, rect, state, now, fonts):
    pygame.draw.rect(surf, PANEL, rect, border_radius=12)
    surf.blit(fonts["title"].render("HEART RATE", True, TEXT), (rect.x + 20, rect.y + 16))

    live = state.last_heart is not None and now - state.last_heart < NO_DATA_S
    has_bpm = live and state.bpm > 0

    # Heart icon that beats at the measured rate
    if has_bpm:
        beat = (now * state.bpm / 60) % 1.0
        size = 46 * (1 + 0.25 * math.exp(-beat * 8))
        draw_heart_icon(surf, (rect.x + 70, rect.y + 120), size, RED)
    else:
        draw_heart_icon(surf, (rect.x + 70, rect.y + 120), 46, GRID_DIM)

    # Big BPM number
    num = fonts["big"].render(f"{state.bpm:.0f}" if has_bpm else "--", True, TEXT if has_bpm else MUTED)
    surf.blit(num, (rect.x + 130, rect.y + 70))
    surf.blit(fonts["title"].render("BPM", True, MUTED), (rect.x + 140 + num.get_width(), rect.y + 132))

    # Waveform plot
    plot = pygame.Rect(rect.x + 20, rect.y + 210, rect.width - 40, rect.height - 240)
    pygame.draw.rect(surf, BG, plot, border_radius=8)
    for i in range(1, 4):  # faint grid lines
        gy = plot.y + plot.height * i // 4
        pygame.draw.line(surf, GRID_DIM, (plot.x, gy), (plot.right, gy), 1)
    surf.blit(fonts["small"].render("pulse waveform (filtered)", True, MUTED), (plot.x + 10, plot.y + 8))

    wave = list(state.wave)
    if len(wave) > 1:
        lo, hi = min(wave), max(wave)
        span = (hi - lo) or 1.0
        pad = 30
        pts = [
            (plot.x + plot.width * i / (WAVE_SAMPLES - 1),
             plot.bottom - pad - (v - lo) / span * (plot.height - 2 * pad))
            for i, v in enumerate(wave)
        ]
        pygame.draw.lines(surf, RED if live else GRID_DIM, False, pts, 2)

    if not live:
        msg = fonts["title"].render("NO HEART DATA", True, MUTED)
        surf.blit(msg, (plot.centerx - msg.get_width() // 2, plot.centery - msg.get_height() // 2))
    elif not has_bpm:
        msg = fonts["small"].render("finding pulse... keep your finger still", True, MUTED)
        surf.blit(msg, (rect.x + 130, rect.y + 165))


# ----------------------------- main program -----------------------------
def list_ports():
    if serial is None:
        sys.exit("pyserial is not installed. Run:  pip install pyserial")
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No serial ports found. Is the board plugged in?")
    for p in ports:
        print(f"{p.device:30s} {p.description}")


def main():
    ap = argparse.ArgumentParser(description="Heartbeat Sensor laptop display")
    ap.add_argument("--radar", help="serial port of the radar board (also sends the beacon lines)")
    ap.add_argument("--heart", help="serial port of the heart-rate board")
    ap.add_argument("--demo", action="store_true", help="show fake data, no boards needed")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--log", help="save every reading to this CSV file")
    args = ap.parse_args()

    if args.list:
        list_ports()
        return

    ports = [p for p in dict.fromkeys([args.radar, args.heart]) if p]
    if not ports and not args.demo:
        print("No ports given, so starting in demo mode. Use --list to find your boards.")
        args.demo = True
    if ports and serial is None:
        sys.exit("pyserial is not installed. Run:  pip install pyserial")

    q = queue.Queue()
    for p in ports:
        threading.Thread(target=serial_reader, args=(p, q), daemon=True).start()

    log = open(args.log, "w") if args.log else None

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Heartbeat Sensor")
    fonts = {
        "small": pygame.font.SysFont("consolas,menlo,dejavusansmono,monospace", 15),
        "title": pygame.font.SysFont("consolas,menlo,dejavusansmono,monospace", 22, bold=True),
        "big": pygame.font.SysFont("consolas,menlo,dejavusansmono,monospace", 96, bold=True),
    }
    clock = pygame.time.Clock()
    state = State()
    demo = Demo() if args.demo else None

    radar_rect = pygame.Rect(20, 20, 620, HEIGHT - 60)
    heart_rect = pygame.Rect(660, 20, WIDTH - 680, HEIGHT - 60)

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_q):
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_b:
                state.range_as_dot = not state.range_as_dot

        now = time.time()
        incoming = demo.lines(now) if demo else []
        while True:
            try:
                kind, port, msg = q.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                state.port_status[port] = msg
            else:
                incoming.append(msg)

        for line in incoming:
            if parse_line(state, line, now) and log:
                log.write(f"{now:.3f},{line}\n")

        screen.fill(BG)
        draw_radar(screen, radar_rect, state, now, fonts)
        draw_heart(screen, heart_rect, state, now, fonts)

        if demo:
            footer = "DEMO MODE - fake data"
        else:
            footer = "   ".join(f"{p}: {s}" for p, s in state.port_status.items()) or "connecting..."
        screen.blit(fonts["small"].render(footer, True, MUTED), (20, HEIGHT - 30))

        pygame.display.flip()
        clock.tick(60)

    if log:
        log.close()
    pygame.quit()


if __name__ == "__main__":
    main()
