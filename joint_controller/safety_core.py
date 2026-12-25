"""Safety logic (Pico S). Pure Python, no hardware imports. Shares no code, sensor or relay with Pico J.
Three relays, one driver each: K1 in the 24 V loop (holds contactor S01), K2 bed rail, K3 hotend + iron rail.
TRIPPED  -> start button, everything downstream proven dead ->
STARTING    K1 closed, K2 K3 open: donor 24 V must come, both rails must stay dead for 2 s, fan, sensors and heartbeat must be good ->
ARMED       all closed. Any fault -> TRIPPED, all open, until the button is released and pressed again.
Every 'must be dead' test is also a weld test, and every rail must read live while ARMED, so a broken sense wire is found at each start.
LOCKED faults need the S board unplugged: they mean that a contact is welded or bypassed, which a restart would hide."""
TIP_MS = 6000; HEAT_MS = 2000; BEAT_MS = 500; AIR_MS = 1000; SENSOR_MS = 1500; DOOR_MS = 20; LOOP_MS = 20; PRESS_MS = 50
QUIET_MS = 2000        # both rails dead and all inputs good this long before K2 and K3 close
START_MS = 120000      # K1 may hold this long without heat: Klipper needs a FIRMWARE_RESTART after its board lost power
DONOR_ON_MS = 5000     # donor supply must be up this long after K1 (EST; also fails if S03 was released too early)
DONOR_OFF_MS = 5000    # and gone this long after a stop (EST: measure the hold-up time with K2 and K3 open)
WELD_MS = 100          # a rail live behind an open relay this long is a welded relay, not a relay still opening
RAIL_MS = 1500         # a rail dead behind a closed relay: fuse, relay or sense wire. Longer than AIR_MS, because S14 also opens K3
BYPASS_MS = 200        # a door switch says open while the loop is live: its NC contact is bridged or stuck
SENSE_RISE = 60        # sleeve this much warmer although the iron output was never seen live: sense wire broken
ATTEND_WARN_MS = 120000   # buzzer this long before a commissioning time-out
SLEEVE_MAX = 430; HOTEND_MAX = 300; SENSOR_MIN = -10
LOCKED = ('contactor_stuck', 'k2_welded', 'k3_welded', 'door1_bypassed', 'door2_bypassed')
TIMERS = ('tip', 'heat', 'air', 'door1', 'door2', 'loop', 'donor_on', 'donor_off', 'k2', 'k3', 'bed_dead', 'hot_dead', 'by1', 'by2')

class Safety:
    def __init__(s, now, attend=0):
        """attend: during commissioning, ms after which someone must have pressed S03 again or the heat goes off. 0 = not required."""
        s.attend = attend; s.att = now; s.arel = False; s.adown = None; s.st = 'TRIPPED'; s.why = ['power_on']; s.wait = []; s.lock = []; s.t = now; s.rel = False; s.down = None; s.held = dict.fromkeys(TIMERS); s._fresh(now)
    def _fresh(s, now):
        s.beat = now; s.beats = 0; s.ts = {'sleeve': now, 'hotend': now}; s.seen = False; s.cool = None
        for k in TIMERS: s.held[k] = None
    def _for(s, name, active, now):
        """How long a condition has lasted, ms (-1 = not active)."""
        if not active: s.held[name] = None; return -1
        if s.held[name] is None: s.held[name] = now
        return now - s.held[name]
    def _locks(s, now, i):
        """Contacts that did not open, or were bypassed. Checked in every state."""
        out = []
        if s._for('donor_off', s.st == 'TRIPPED' and i['donor'], now) > DONOR_OFF_MS: out.append('contactor_stuck')      # S01, S04 or K1
        if s._for('k2', s.st != 'ARMED' and i['bed'], now) > WELD_MS: out.append('k2_welded')
        if s._for('k3', s.st != 'ARMED' and (i['hot'] or i['iron']), now) > WELD_MS: out.append('k3_welded')
        for k, t in (('door1', 'by1'), ('door2', 'by2')):
            if s._for(t, i[k] and i['loop'], now) > BYPASS_MS: out.append(k + '_bypassed')
        return out
    def step(s, now, i):
        """i: tip_down; loop (24 V loop live just ahead of K1); door1, door2 (NO contact closed = door open); donor (24 V behind S01);
        bed (behind K2); hot (behind K3); iron (behind the iron MOSFET); iron_gap (off seen since last call); air (24 V at the K3 side of S14);
        beat (edge since last call); sleeve, hotend (C or None); start (button). Returns (K1, K2, K3). Call at least every 20 ms."""
        f = []; w = []; go = s.st != 'TRIPPED'; armed = s.st == 'ARMED'
        for k in ('door1', 'door2'):
            if s._for(k, i[k], now) >= DOOR_MS: f.append(k)
        if s._for('loop', not i['loop'], now) >= LOOP_MS: f.append('loop_open')                            # E-stop, cut-off, door or smoke
        for k, lim in (('sleeve', SLEEVE_MAX), ('hotend', HOTEND_MAX)):
            v = i[k]
            if v is not None:
                s.ts[k] = now
                if not v <= lim: f.append(k + '_hot')                                                      # NaN also trips
                elif v < SENSOR_MIN: f.append(k + '_sensor')
            elif now - s.ts[k] > SENSOR_MS: f.append(k + '_sensor')
        if s._for('tip', i['tip_down'], now) > TIP_MS or (i['tip_down'] and not armed): f.append('tip_down')
        if i['iron_gap']: s.held['heat'] = None
        if s._for('heat', i['iron'], now) > HEAT_MS: f.append('iron_stuck_on')
        if i['iron']: s.seen = True
        if armed and not s.seen and i['sleeve'] is not None:
            s.cool = i['sleeve'] if s.cool is None else min(s.cool, i['sleeve'])
            if i['sleeve'] > s.cool + SENSE_RISE: f.append('iron_sense')
        for k in s._locks(now, i):
            if k not in s.lock: s.lock.append(k)
        f += s.lock
        if i['beat']: s.beat = now; s.beats += 1
        if now - s.beat > BEAT_MS or s.beats < 3: w.append('heartbeat')                                    # these may be missing while things start up
        if armed and s.attend:                                                                             # a fresh press: release, then 50 ms closed. A taped button never counts
            if not i['start']: s.arel = True; s.adown = None
            elif s.arel:
                if s.adown is None: s.adown = now
                if now - s.adown >= PRESS_MS: s.att = now; s.arel = False
            if now - s.att > s.attend: f.append('nobody_there')
        if s._for('air', not i['air'], now) >= AIR_MS or (not i['air'] and not armed): w.append('airflow')
        no24 = s._for('donor_on', go and not i['donor'], now)
        if armed:
            f += w
            if no24 >= LOOP_MS: f.append('donor_24v_lost')
            if s._for('bed_dead', not i['bed'], now) > RAIL_MS: f.append('bed_rail_dead')
            if s._for('hot_dead', not i['hot'], now) > RAIL_MS: f.append('hot_rail_dead')
        elif go:
            if no24 > DONOR_ON_MS: f.append('no_donor_24v')
            if not i['donor']: w.append('donor_24v')
            if i['bed'] or i['hot'] or i['iron']: w.append('rail_live')
            s.wait = w
            if f or w: s.t = now                                                                           # t = start of the good spell
            if now - s.t0 > START_MS: f += w or ['start_timeout']
            elif not f and now - s.t >= QUIET_MS: s.st = 'ARMED'; s.att = now; s.arel = False; s.adown = None; s.wait = []; s.seen = False; s.cool = None; s.held['bed_dead'] = s.held['hot_dead'] = None
        if go:
            if f: s.st = 'TRIPPED'; s.why = f; s.wait = []; s.t = now
        else:
            s.why = s.why + [k for k in s.lock if k not in s.why]
            s._button(now, i['start'], [k for k in f if k != 'iron_stuck_on'], i)
        return s.out()
    def _button(s, now, pressed, f, i):
        """Needs release, then a press of 50 ms, so a jammed or taped button does nothing. K1 closes while S03 is still held; S04 then seals."""
        if not pressed: s.rel = True; s.down = None; return
        if not s.rel: return
        if s.down is None: s.down = now
        if now - s.down < PRESS_MS: return
        s.rel = False
        s.wait = f + [k + '_live' for k in ('donor', 'bed', 'hot', 'iron') if i[k]]                        # why a start was refused
        if not s.wait: s.st = 'STARTING'; s.why = []; s._fresh(now); s.t = s.t0 = now
    def warn(s, now): return bool(s.attend) and s.st == 'ARMED' and now - s.att > s.attend - ATTEND_WARN_MS
    def out(s): return s.st != 'TRIPPED', s.st == 'ARMED', s.st == 'ARMED'
