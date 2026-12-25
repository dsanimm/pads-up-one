# Klipper extra: link to the joint controller (Pico J) for Pads-Up One. Copy to klipper/klippy/extras/
#
# Newline JSON over USB, protocol in joint_controller/main_j.py. J times each joint and sends events; this file
# moves the servo and the solder: {"id":7,"cmd":"joint","j":"U1.GND","cls":"pad","post":3}
#   <- {"id":7,"ev":"down"}  <- {"id":7,"ev":"feed","mm":2.5}  <- {"id":7,"ev":"lift"}  <- {"id":7,"ok":true,...}
# J has the failure ladder and names the next step; the two reheats are done here, anything else stops the job.
# {"cmd":"status","run":1} once a second tells J that Klipper is ready. Without it, or after "halt", J stops its heartbeat to
# the safety board, which then cuts all power.
# Beyond JOB_FORMAT.md: VERIFY also takes CHK=, COMB_POWER takes lists (V=4,8), posts may be given as net names.
# Vision runs outside Klipper, in padsup_look.py. LOOK asks it three things through the remote method padsup_look:
#   {"req":1,"step":"views","what":"part","ref":"U1",...}        -> {"ok":true,"views":[[X,Y,Z],...]}   head poses for the pictures
#   {"req":2,"step":"shot","n":0,"pos":[X,Y,Z],...}  per picture -> {"ok":true}
#   {"req":3,"step":"judge",...}                                 -> {"ok":true,"dx":0.1,"dy":-0.05,"dtheta":0.01}  or {"ok":false,"err":"why"}
# Answers come back on the API endpoint padsup/result, with "req". No service, no camera or no answer stops the job.
import json, logging, math, os, re, shlex, subprocess

ARG_RE = re.compile(r'([A-Za-z_]\w*)=("[^"]*"|.*?)(?=\s+[A-Za-z_]\w*=|\s*$)')
COMB_X, COMB_Y0, COMB_PITCH, COMB_N = 230., 62., 3., 32
CLASSES = ('post', 'pad', 'hole', 'small', 'big')
AGAIN = {'part': 2, 'wire': 2}           # looks that are repeated from another place when the pictures are refused: so many times at most
SCRAP = ('ALIGN', 'JOINT', 'VERIFY', 'TUG', 'COMB_SHORTS', 'COMB_FLASH', 'SELFTEST')     # faults of the product: on_fail: scrap ejects it
LOOKS = ('tray', 'part', 'wire', 'lid', 'lid_bed', 'bed_clear', 'comb')
ALIGN_MAX = .40                         # rules.ALIGN_MAX
TURN_MAX = .35                          # rad. More is no placing error: wrong unit or wrong part
LOOK_Z = 36.                            # Z for crossing the bed between two pictures (rules of the planner: SAFE)
TABLE_X = (240., 300.)                  # the bed mesh fades out between these tool X: the turntable stands on the frame

class PadsupLink:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.fileout = self.printer.get_start_args().get('debugoutput')
        self.port = config.get('serial', None)
        self.baud = config.getint('baud', 115200)
        self.simulate = config.getboolean('simulate', False)
        # simulate only: joint ids, test names or command names that shall fail; name*2 = twice
        self.sim_fail = {}
        for n in config.getlist('simulate_fail', ()):
            n, _, k = n.partition('*')
            self.sim_fail[n] = int(k or 99)
        # simulate only. Without it LOOK fails, as on a machine without a camera. Measured part offsets: U1=0.1/-0.05/0.01, ...
        cam = config.getlist('simulated_camera_for_tests', None)
        if cam is not None and not self.simulate:
            raise config.error("padsup_link: simulated_camera_for_tests needs simulate: True")
        self.sim_cam = None if cam is None else {
            k: [float(x) for x in v.split('/')] for k, v in
            (c.split('=') for c in cam if '=' in c)}
        self.on_fail = config.getchoice('on_fail', ['pause', 'scrap', 'error'], 'pause')
        self.scrap_limit = config.getint('scrap_limit', 1, minval=1)
        self.judged = None              # part or wire: that look was refused on its pictures
        self.scraps = 0                 # products in a row that were given up without a person
        if not self.simulate and self.port is None:
            raise config.error("padsup_link: serial: is needed without simulate: True")
        self.t_reply = config.getfloat('reply_timeout', 2., above=0.)
        self.t_joint = config.getfloat('joint_timeout', 65., above=0.)
        self.t_look = config.getfloat('look_timeout', 60., above=0.)
        self.iron_temp = config.getint('iron_temp', 390, minval=200, maxval=400)
        self.reheat_mm = config.getfloat('reheat_solder', 1., minval=0.)
        self.t_cool = config.getfloat('cool_timeout', 900., above=0.)
        self.t_flash = config.getfloat('flash_timeout', 600., above=0.)
        self.t_boot = config.getfloat('boot_wait', 2., minval=0.)
        self.fw_dir = os.path.expanduser(config.get('firmware_dir', ''))
        self.flash_cmd = {True: config.get('flash_command', None),
                          False: config.get('flash_command_resident', None)}
        self.flasher = None
        self.flash_log = config.get('flash_log', '/tmp/padsup_flash.log')
        # Vacuum sensor on the Klipper MCU
        self.kpa = 0.
        vpin = config.get('vacuum_pin', None)
        self.vac = vpin is not None
        if self.vac:
            z = config.getfloat('vacuum_adc_zero', .09)
            f = config.getfloat('vacuum_adc_full', .91)
            self.v_scale = config.getfloat('vacuum_full_kpa', -100.) / (f - z)
            self.v_zero = z
            self.v_ok = config.getfloat('vacuum_ok_kpa', -25., below=0.)
            adc = self.printer.lookup_object('pins').setup_pin('adc', vpin)
            adc.setup_adc_sample(.05, .001, 8)
            adc.setup_adc_callback(self._vac_cb)
        # Link state
        self.ser = self.fd_handle = None
        self.buf = b''
        self.seq = 0
        self.unanswered = 0             # heartbeats since J last said anything
        self.wait = {}
        self.fault = ''
        self.last = {}
        self.status = {}
        self.sim_tries = 0
        self.raw = None                 # list of lines while J is a bare serial bridge
        self.posts = {}                 # wire -> comb post
        self.joint = None               # last joint: request, position
        self.uart = None                # posts of the product's (TX, RX)
        self.product = ''
        self.parts = {}                 # REF -> (dx, dy, dtheta) of its last LOOK WHAT=part
        self.align_failed = None        # REF: no joint until ALIGN works or a person types ALIGN REF=NONE
        self.align_at = None            # where the head stood at the last ALIGN, and the offset it got there with
        self.comb_ok = False            # COMB_CHECK passed in this assembly
        self.bad = []                   # what LOOK and COMB_CHECK found, reported by _VERDICT when the head is back
        self.next = self.mesh = None
        for ev, cb in [('klippy:connect', self._connect),
                       ('klippy:ready', self._ready),
                       ('klippy:shutdown', self._shutdown),
                       ('klippy:disconnect', self._disconnect),
                       ('gcode:command_error', self._gcode_error)]:
            self.printer.register_event_handler(ev, cb)
        self.printer.lookup_object('webhooks').register_endpoint(
            'padsup/result', self._remote_result)
        for name, help in [
                ('JOINT', 'Solder one joint: ID= CLASS=post|pad|hole|small|big WIRE='),
                ('VERIFY', 'Part-side check: ID= WIRE= POST='),
                ('TUG', 'Pull the wire DX mm (at most 0.3) away from the joint while J records'),
                ('ALIGN', 'Shift the next moves by the measured offset of a part at a pad: REF= DX= DY=, or REF=NONE'),
                ('COMB_SHORTS', 'Matrix test: WIRES=a,b,...'),
                ('COMB_POWER', 'Product power: ON=1|0 V=<posts> GND=<posts> AMAX='),
                ('COMB_FLASH', 'Flash: TX= RX= BOOT= GND= PWR= FILE='),
                ('SELFTEST', 'One function test: NAME='),
                ('JC_COUPON', 'Iron leakage and drive self-check, iron up and hot'),
                ('JC_CLEAR', 'Clear a joint controller fault after fixing the cause'),
                ('_JC_HELLO', None), ('_JC_IRON', None), ('_JC_SAFE', None),
                ('_JC_COLD', None), ('_ROCK_OK', None),
                ('_COMB_OPEN', None), ('_VERDICT', None),
                ('_VACUUM_CHECK', None), ('_LOOK_WAIT', None)]:
            self.gcode.register_command(name, getattr(self, 'cmd' + name.lower()
                if name[0] == '_' else 'cmd_' + name.lower()), desc=help)

    # ---------------------------------------------------------------- bed mesh and turntable
    # Klipper adds the bed mesh for the whole X range and holds its edge value outside the bed. Right for the comb, which is
    # clipped to the bed, wrong for the turntable, which stands on the frame: there it would change with wherever the bed is in Y.
    # This sits between G-code and bed_mesh and takes the mesh out again over the table.
    def _connect(self):
        self.mesh = self.printer.lookup_object('bed_mesh', None)
        if self.mesh is not None:
            self.next = self.printer.lookup_object('gcode_move').set_move_transform(
                self, force=True)
    def _off_bed(self, x, y):
        m = self.mesh.z_mesh
        if m is None:
            return 0.
        a, b = TABLE_X
        return m.calc_z(x, y) * min(1., max(0., (x + m.mesh_offsets[0] - a) / (b - a)))
    def get_position(self):
        p = list(self.next.get_position())
        p[2] += self._off_bed(p[0], p[1])
        return p
    def move(self, newpos, speed):
        p = list(newpos)
        p[2] -= self._off_bed(p[0], p[1])
        self.next.move(p, speed)

    # ---------------------------------------------------------------- serial
    def _ready(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        if self.simulate:
            self.gcode.respond_info("padsup_link: SIMULATED joint controller")
            return
        self._open()
        self.reactor.register_timer(self._heartbeat, self.reactor.NOW)
    def _open(self):
        import serial
        self._close()
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0,
                                     write_timeout=.2)
        except (OSError, serial.SerialException) as e:
            self.fault = "cannot open J: %s" % (e,)
            logging.warning("padsup_link: %s", self.fault)
            return
        self.buf, self.fault, self.unanswered = b'', '', 0
        self.fd_handle = self.reactor.register_fd(self.ser.fileno(), self._read)
    def _close(self):
        if self.fd_handle is not None:
            self.reactor.unregister_fd(self.fd_handle)
            self.fd_handle = None
        if self.ser is not None:
            self.ser.close()
            self.ser = None
    def _heartbeat(self, eventtime):
        # J switches the iron off and stops its heartbeat to the safety board after 5 s without this.
        # The reactor lives on after a shutdown, so stop here. Never talk into a serial bridge
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        if self.ser is not None and self.raw is None:
            if self.unanswered >= 3 and not self.fault:
                self._trip("joint controller silent for 3 s")
            self.unanswered += 1
            self._write({'cmd': 'status', 'run': 1})
        return eventtime + 1.
    def _write(self, msg):
        try:
            self.ser.write(json.dumps(msg, separators=(',', ':')).encode()
                           + b'\n')
            return True
        except Exception as e:
            self._lost("write: %s" % (e,))
            return False
    def _read(self, eventtime):
        try:
            data = self.ser.read(4096)
        except Exception as e:
            return self._lost("read: %s" % (e,))
        if not data:
            return self._lost("end of file")
        self.unanswered = 0
        self.buf = (self.buf + data)[-65536:]
        *lines, self.buf = self.buf.split(b'\n')
        for line in lines:
            try:
                m = json.loads(line)
                mid, ev = m.get('id'), m.get('ev')
            except (ValueError, AttributeError):
                if self.raw is None:
                    logging.warning("padsup_link: bad line %r", line[:200])
                continue
            if self.raw is not None:
                self.raw.append(m)
            elif mid in self.wait:
                self._deliver(mid, m)
            elif ev in ('fault', 'power_trip'):
                self._trip("joint controller: %s %s" % (ev, m.get('why')))
            elif 't' in m:
                self.status = m
                if m.get('fault') and not self.fault:
                    self._trip("joint controller: fault %s" % (m['fault'],))
    def _deliver(self, mid, m):
        q = self.wait[mid]
        q[1].append(m)
        q[0].complete(True)
    def _lost(self, why):
        if self.ser is None:
            return
        self._close()
        self._trip("link to the joint controller lost (%s)" % (why,))
    def _trip(self, why):
        # Lift now, wake every waiting command, stop a running file
        self.fault = why
        self._lift_iron()
        busy = bool(self.wait)
        for mid in self.wait:
            self._deliver(mid, {'ok': False, 'err': why})
        self.gcode.respond_raw("!! " + why)
        if not busy and self._state()['assembly'] and self._sd_active():
            self.reactor.register_callback(
                lambda e: self.gcode.run_script("PAUSE"))
    def _ask(self, timeout=None, on_event=None, even_faulty=False, **msg):
        if self.simulate:
            return self._sim(msg, on_event)
        if self.ser is None or (self.fault and not even_faulty):
            return {'ok': False, 'err': self.fault or 'J is not connected', 'dead': True}
        self.seq += 1
        mid = msg['id'] = self.seq
        r = self._wait_for(mid, lambda: self._write(msg),
                           timeout or self.t_reply, on_event)
        logging.info("padsup_link: %s -> %s", json.dumps(msg), json.dumps(r))
        self.last = dict(r, cmd=msg['cmd'])
        return r
    def _wait_for(self, mid, send, timeout, on_event=None):
        end = self.reactor.monotonic() + timeout
        self.wait[mid] = [self.reactor.completion(), []]
        try:
            if send() is False:
                return {'ok': False, 'err': self.fault, 'dead': True}
            while True:
                if self.wait[mid][0].wait(end) is None:
                    return {'ok': False, 'err': 'no answer in %.0f s' % (timeout,), 'dead': True}
                todo = self.wait[mid][1]
                self.wait[mid] = [self.reactor.completion(), []]
                for m in todo:
                    if 'ok' in m:
                        if 'err' not in m and not m['ok']:
                            m['err'] = m.get('why') or m.get('bad') or 'failed'
                        return m
                    if on_event is not None:
                        on_event(m)
        finally:
            del self.wait[mid]
    def _sim(self, msg, on_event):
        # Same event order as J, no hardware
        bad = False
        for n in (msg.get('j'), msg.get('name'), msg['cmd']):
            if not bad and self.sim_fail.get(n, 0):
                self.sim_fail[n] -= 1
                bad = True
        if msg['cmd'] == 'joint':
            mm = [0 if msg.get('dry') else msg.get('mm', 2.5)]
            if msg['cls'] == 'hole' and not msg.get('retry'):
                mm = [3., 6.]
            for m in [{'ev': 'down'}] + [{'ev': 'feed', 'mm': q} for q in mm] + [{'ev': 'lift'}]:
                on_event(m)
        elif msg['cmd'] == 'tug':
            on_event({'ev': 'tug_go'})
        r = {'ok': not bad, 'v': 'fail' if bad else 'pass'}
        if bad:
            self.sim_tries += 1
            r.update(err='simulated failure', ladder={'next': (
                'reheat_dry', 'reheat_solder', 'second_wire')[
                    min(self.sim_tries, 3) - 1]})
        logging.info("padsup_link sim: %s -> %s", json.dumps(msg), r)
        return r

    # ---------------------------------------------------------------- helpers
    def _state(self):
        return self.printer.lookup_object('gcode_macro _PU').variables
    def _set(self, **kw):
        m = self.printer.lookup_object('gcode_macro _PU')
        m.variables = dict(m.variables, **kw)
    def _run(self, script):
        self.gcode.run_script_from_command(script)
    def _settle(self):
        # Everything queued (moves, servos, feeds) is physically done after this
        self.toolhead.wait_moves()
    def _args(self, gcmd):
        # Own parser: Klipper cuts parameters at '#', and wire names are like GND#1
        line = gcmd.get_commandline().split(';')[0]
        line = line[line.upper().find(gcmd.get_command()):]
        return {k.upper(): v.strip().strip('"')
                for k, v in ARG_RE.findall(line)}
    def _need(self, gcmd, args, *names):
        for n in names:
            if not args.get(n):
                raise gcmd.error("%s: %s= missing" % (gcmd.get_command(), n))
        return [args[n] for n in names]
    def _num(self, gcmd, args, name, default=None):
        try:
            return float(args.get(name, default))
        except (TypeError, ValueError):
            raise gcmd.error("%s: bad or missing %s=" % (gcmd.get_command(), name))
    def _guard(self, gcmd, iron_up=True, power_off=False):
        s = self._state()
        if not s['assembly']:
            raise gcmd.error("%s: only between ASSEMBLY_BEGIN and ASSEMBLY_END"
                             % (gcmd.get_command(),))
        if iron_up and s['iron']:
            raise gcmd.error("%s: iron is down" % (gcmd.get_command(),))
        if power_off and s['power']:
            raise gcmd.error("%s: COMB_POWER ON=0 first" % (gcmd.get_command(),))
        return s
    def _sd_active(self):
        sd = self.printer.lookup_object('virtual_sdcard', None)
        return sd is not None and sd.is_active()
    def _fail(self, gcmd, what, r, judged=False):
        # dead: the machine or the job is at fault, not the product
        msg = "%s failed: %s" % (what, r.get('err', 'no reason given'))
        if 'ladder' in r:
            msg += " (next step: %s)" % (r['ladder'].get('next'),)
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if self.on_fail != 'error' and sd is not None and sd.is_cmd_from_sd():
            self.gcode.respond_raw("!! " + msg)
            s = self._state()
            # Once the tails are cut, cells may be on board: a bad product with cells is for a person, never for the bin
            if (self.on_fail == 'scrap' and (judged or what.split()[0] in SCRAP) and s['assembly'] and not s['cut']
                    and not r.get('dead') and not self.fault and self.scraps < self.scrap_limit):
                self.scraps += 1
                logging.info("padsup_link: product given up: %s", msg)
                self.gcode.respond_raw("!! This product is given up and goes into the reject bin")
                self._run("PADSUP_SCRAP")
                sd.set_file_position(sd.file_size)      # the rest of the job is skipped, the file ends as usual
                return
            self._run("PAUSE")
            return
        raise gcmd.error(msg)
    def _post(self, gcmd, v):
        # a post number, or a wire or net whose post joint was made in this job
        if v is None or v.lower() in ('', 'none', '-1'):
            return None
        if v.lower().startswith('post'):
            v = v[4:]
        if v.isdigit() and int(v) < COMB_N:
            return int(v)
        for w, p in self.posts.items():
            if v in (w, w.split('#')[0]):
                return p
        raise gcmd.error("%s: '%s' is neither a post 0..%d nor a wired net"
                         % (gcmd.get_command(), v, COMB_N - 1))
    def _lift_iron(self):
        # Bypasses the move queue: about 0.15 s faster, and works while a command is stuck
        if self.fileout or self.printer.is_shutdown():
            return
        servo = self.printer.lookup_object('servo iron')
        servo.gcrq.rqueue.clear()
        servo.gcrq.send_async_request(servo._get_pwm_from_angle(
            self.printer.lookup_object('gcode_macro _PU_CFG').variables['iron'][0]))
        self._set(iron=0)
    def _gcode_error(self):
        if self._state()['iron']:
            self._lift_iron()
    def _shutdown(self):
        # J: heater and product power off, no more heartbeat, so the safety board opens its relays
        if self.flasher is not None:
            self.flasher.kill()         # J is a serial bridge: it ends 7 s after the last byte and gets no heartbeat request
        elif self.ser is not None and self.raw is None:
            self._write({'cmd': 'halt'})
    def _disconnect(self):
        self._shutdown()                # RESTART, FIRMWARE_RESTART and a stopped service count as well
        self._close()

    # ---------------------------------------------------------------- joints
    def cmd_joint(self, gcmd):
        a = self._args(gcmd)
        jid, wire = self._need(gcmd, a, 'ID', 'WIRE')
        cls = a.get('CLASS', '').lower()
        s = self._guard(gcmd, power_off=True)
        if cls not in CLASSES:
            raise gcmd.error("JOINT: CLASS=post|pad|hole|small|big")
        if not s['needle'] or s['pick']:
            raise gcmd.error("JOINT: the needle must be down and the pick up")
        if not s['heat']:
            raise gcmd.error("JOINT: the iron was switched off for good (KNIFE_CUT, ATTENDED or an error)")
        if (cls == 'post') == bool(s['wire']):
            raise gcmd.error("JOINT: a wire starts at a comb post, and only there")
        if s['align'] and s['align'] != jid.split('.')[0]:
            raise gcmd.error("JOINT %s: positions are shifted for %s, ALIGN REF=NONE first" % (jid, s['align']))
        if s['align']:
            for i in range(2):
                (p, o), (p0, o0) = self._xy()[i], self.align_at[i]
                if abs(p - p0) < .001 and abs(o - o0) > .02:
                    raise gcmd.error("JOINT %s: no %s move since ALIGN, the head still stands at the old place" % (jid, 'XY'[i]))
        if cls != 'post' and self.align_failed:
            raise gcmd.error("JOINT %s: ALIGN of %s failed. ALIGN REF=NONE accepts the nominal position" % (jid, self.align_failed))
        if cls == 'post' and not self.comb_ok:
            raise gcmd.error("JOINT %s: COMB_CHECK has not passed in this assembly" % (jid,))
        if cls == 'post':
            self.posts[wire] = self._post_here(gcmd, jid)
        elif wire not in self.posts:
            raise gcmd.error("JOINT %s: wire %s has no post joint" % (jid, wire))
        elif not s['align']:
            gcmd.respond_info("JOINT %s: no ALIGN, the nominal position is used" % (jid,))
        req = {'j': jid, 'cls': cls, 'post': self.posts[wire],
               'chk': self._chk(gcmd, a)}
        if a.get('COMMONED', '0') != '0':
            req['commoned'] = True
        self.joint = (req, self._real())
        self.sim_tries = 0
        r = self._ladder(self._solder(req), None)
        self._set(wire=1)               # assume it is stuck, even after a failure
        if not r['ok']:
            return self._fail(gcmd, "JOINT " + jid, r)
        gcmd.respond_info("JOINT %s ok, breakthrough %s ms, contact %s ms" % (
            jid, r.get('t_break'), r.get('contact')))
    def _solder(self, req, **more):
        self._settle()
        try:
            return self._ask(self.t_joint, self._joint_event, cmd='joint',
                             **dict(req, **more))
        finally:
            if self._state()['iron']:
                self._lift_iron()
            self._run("TOOL_UP TOOL=iron")
            self._settle()
    def _joint_event(self, m):
        if m['ev'] == 'down':
            self._run("TOOL_DOWN TOOL=iron")
        elif m['ev'] == 'feed' and m.get('mm'):
            self._run("_SOLDER LEN=%.3f" % (m['mm'],))
        elif m['ev'] == 'lift':
            self._lift_iron()
    def _ladder(self, r, check):
        # The reheats need the iron still over the last joint
        for i in range(4):
            step = r.get('ladder', {}).get('next')
            if (r['ok'] or self.fault or self.joint is None
                    or step not in ('reheat_dry', 'reheat_solder')
                    or any(abs(p - q) > .3
                           for p, q in zip(self._real(), self.joint[1]))):
                break
            req = self.joint[0]
            self.gcode.respond_info("%s: %s, %s" % (req['j'], r['err'], step))
            more = {'dry': 1} if step == 'reheat_dry' else {'mm': self.reheat_mm}
            r = self._solder(req, retry=1, **more)
            if r['ok'] and check is not None:
                r = check()
        return r
    def _pos(self):
        g = self.printer.lookup_object('gcode_move').get_status()
        return tuple(g['gcode_position'][:3])
    def _real(self):
        # Where the head stands, offsets included: does not jump when ALIGN changes the coordinates
        g = self.printer.lookup_object('gcode_move').get_status()
        return tuple(g['position'][:3])
    def _post_here(self, gcmd, jid):
        x, y = self._pos()[:2]
        n = int(round((y - COMB_Y0) / COMB_PITCH))
        if (abs(x - COMB_X) > 1. or not 0 <= n < COMB_N
                or abs(COMB_Y0 + n * COMB_PITCH - y) > .6):
            raise gcmd.error("JOINT %s: X%.2f Y%.2f is not at a comb post"
                             % (jid, x, y))
        if jid.lower() != 'post%d' % n:
            raise gcmd.error("JOINT %s: the iron is at post%d" % (jid, n))
        return n
    def _chk(self, gcmd, a):
        c = a.get('CHK', 'none').split(':')
        try:
            if c[0] == 'd':
                return {'k': 'd', 'gnd': self._post(gcmd, 'GND')}
            if c[0] == 'led':
                return {'k': 'led', 'a': self._post(gcmd, c[1]),
                        'c': self._post(gcmd, c[2])}
            if c[0] == 'r':
                return {'k': 'r', 'to': self._post(gcmd, c[1]),
                        'ohm': float(c[2]), 'tol': float((c + [.1])[3])}
            if c[0] == 'c':
                return {'k': 'c', 'to': self._post(gcmd, c[1]),
                        'uf': float(c[2])}
            if c[0] == 'none':
                return {'k': 'none'}
        except (IndexError, ValueError):
            pass
        raise gcmd.error("%s: bad CHK=%s" % (gcmd.get_command(), a['CHK']))
    def _xy(self):
        g = self.printer.lookup_object('gcode_move').get_status()
        return [(g['position'][i], g['homing_origin'][i]) for i in range(2)]
    def cmd_align(self, gcmd):
        a = self._args(gcmd)
        ref, = self._need(gcmd, a, 'REF')
        self._guard(gcmd)
        old = self.align_at             # an axis that has not moved since the ALIGN before this one keeps that offset
        self.align_at = [o if o and abs(o[0] - q[0]) < .001 else q
                         for q, o in zip(self._xy(), old or (None, None))]
        if ref.upper() == 'NONE':
            self.align_failed = None
            return self._shift('', 0., 0.)
        x, y = self._num(gcmd, a, 'DX'), self._num(gcmd, a, 'DY')      # a mistyped ALIGN changes nothing
        self.align_failed = None
        self._shift('', 0., 0.)
        if ref not in self.parts:
            r = {'err': 'no LOOK WHAT=part result for it'}
        else:
            dx, dy, t = self.parts[ref]
            sx, sy = dx - t * y, dy + t * x
            r = {'err': 'the pad is %.2f mm off its place, limit %.2f' % (math.hypot(sx, sy), ALIGN_MAX)}
            if math.hypot(sx, sy) <= ALIGN_MAX:     # false for nan
                return self._shift(ref, sx, sy)
        self.align_failed = ref
        self._fail(gcmd, "ALIGN %s" % (ref,), r)
    def _shift(self, ref, sx, sy):
        # No axis moves here, only the next coordinates change. Always from the nominal offset, so two ALIGN never add up
        c = self.printer.lookup_object('gcode_macro _PU_CFG').variables
        o = self._state()['origin']
        self._run("SET_GCODE_OFFSET X=%.4f Y=%.4f" % (
            c['b_dx'] + o[0] + sx, c['b_dy'] + o[1] + sy))
        self._set(align=ref)
    def _checked(self, gcmd, what, check):
        r = self._ladder(check(), check)
        if r.get('v') in ('untested', 'unsure'):
            gcmd.respond_info("%s: %s, leave it to photo and self-test" % (what, r['v']))
        elif not r['ok']:
            self._fail(gcmd, what, r)
    def cmd_verify(self, gcmd):
        a = self._args(gcmd)
        jid, wire = self._need(gcmd, a, 'ID', 'WIRE')
        self._guard(gcmd, power_off=True)
        post = self._post(gcmd, a.get('POST') or wire)
        if self.posts.get(wire, post) != post:
            raise gcmd.error("VERIFY %s: wire %s is on post %d" % (
                jid, wire, self.posts[wire]))
        last = self.joint is not None and self.joint[0]['j'] == jid
        chk = (self.joint[0]['chk'] if last and 'CHK' not in a
               else self._chk(gcmd, a))
        self._settle()
        if not last:
            self.joint = None           # the iron is no longer over this joint
        self._checked(gcmd, "VERIFY " + jid, lambda: self._ask(
            30., cmd='verify', j=jid, post=post, chk=chk))
    def cmd_tug(self, gcmd):
        dx = self._num(gcmd, self._args(gcmd), 'DX')
        s = self._guard(gcmd, power_off=True)
        if not .0 < abs(dx) <= .3:
            raise gcmd.error("TUG: DX must be at most 0.3 and not 0")
        if not (s['needle'] and s['wire'] and self.joint) or any(
                abs(p - q) > .3 for p, q in zip(self._real(), self.joint[1])):
            raise gcmd.error("TUG: needs the needle down at the last joint")
        if (dx < 0) != (s['side'] == 'L'):
            raise gcmd.error("TUG: DX=%s pushes the wire, needle side %s pulls with DX%s0"
                             % (dx, s['side'], '<' if s['side'] == 'L' else '>'))
        req = self.joint[0]
        def pull(m):
            if m is None or m['ev'] == 'tug_go':
                self._run("SAVE_GCODE_STATE NAME=pu_tug\nG91\nG1 X%.3f F60\nG4 P100\n"
                          "G1 X%.3f F60\nRESTORE_GCODE_STATE NAME=pu_tug\nM400" % (dx, -dx))
        def check():
            r = self._ask(10., pull, cmd='tug', j=req['j'], post=req['post'],
                          chk=req['chk'], ms=1500)
            if r.get('v') == 'untested':
                pull(None)              # nothing to record, still a mechanical test
            return r
        self._run("WIRE_LOCK")          # its spring lets the wire slip at 0.8 to 1.0 N, so DX does not set the force
        self._settle()
        if req['cls'] == 'post':
            # The wire leads nowhere yet, so there is nothing to measure. The next pad joint reads through the post
            pull(None)
            gcmd.respond_info("TUG %s: pulled, not measured. If it came off, the first pad joint fails with no_break" % (req['j'],))
        else:
            self._checked(gcmd, "TUG " + req['j'], check)
        if not s['locked']:
            self._run("WIRE_FREE")      # leave the idler as it was

    # ---------------------------------------------------------------- comb
    def _simple(self, gcmd, timeout, **msg):
        self._settle()
        r = self._ask(timeout, **msg)
        if not r['ok']:
            self._fail(gcmd, gcmd.get_command(), r)
        return r['ok']
    def cmd_comb_shorts(self, gcmd):
        a = self._args(gcmd)
        wires, = self._need(gcmd, a, 'WIRES')
        self._guard(gcmd, power_off=True)
        nets = {}
        for w in wires.split(','):
            w = w.strip()
            if w:
                nets.setdefault(w.split('#')[0], []).append(self._post(gcmd, w))
        expect = []                     # fuses and low resistors between two nets, net:net:ohm,... : every post of one to every post of the other
        for e in filter(None, a.get('EXPECT', '').split(',')):
            try:
                m, n, ohm = e.split(':')
                expect += [[p, q, float(ohm)] for p in nets[m] for q in nets[n]]
            except (KeyError, ValueError):
                raise gcmd.error("COMB_SHORTS: bad EXPECT=%s, needs net:net:ohm with both nets in WIRES" % (e,))
        self._simple(gcmd, 60., cmd='shorts', groups=list(nets.values()), expect=expect)
    def cmd_comb_open(self, gcmd):
        # For COMB_CHECK. J also reads every post against itself, so that a dead meter does not look like an empty strip.
        # A strip that is not clipped in reads open too: the camera sees that, and the first post joint
        self.comb_ok = False
        self._settle()
        r = self._ask(60., cmd='shorts', groups=[[p] for p in range(COMB_N)], live=1)
        if not r['ok']:
            b = r.get('bad')
            self.bad.append(', '.join(
                "post %d: meter dead" % (q['a'],) if q['k'] == 'dead' else
                "posts %d and %d joined (%s ohm)" % (q['a'], q['b'], q.get('ohm'))
                for q in b[:4]) + (' and %d more' % (len(b) - 4) if len(b) > 4 else '')
                if isinstance(b, list) else r['err'])
    def cmd_verdict(self, gcmd):
        by, bad, self.bad = gcmd.get('BY'), self.bad, []
        asm = self._state()['assembly']
        if by == 'COMB_CHECK':
            self.comb_ok = bool(asm and not bad)
        if not bad:
            return
        if by == 'COMB_CHECK' and not asm:      # nothing is printed yet, so there is nothing to go on with
            raise gcmd.error("COMB_CHECK failed: %s" % ('; '.join(bad),))
        what, self.judged = self.judged, None
        self._fail(gcmd, by, {'err': '; '.join(bad)}, judged=what in ('part', 'wire'))
    def cmd_comb_power(self, gcmd):
        a = self._args(gcmd)
        self._guard(gcmd)
        if not self._num(gcmd, a, 'ON'):
            self._set(power=0)
            self._simple(gcmd, None, cmd='power', on=0)
            return
        v, g = [[self._post(gcmd, p) for p in l.split(',')]
                for l in self._need(gcmd, a, 'V', 'GND')]
        if set(v) & set(g):
            raise gcmd.error("COMB_POWER: V and GND share a post")
        self._set(power=1)              # assume it is live, also after a failure
        self._simple(gcmd, None, cmd='power', on=1, v=v, gnd=g,
                     amax=self._num(gcmd, a, 'AMAX'))
    def cmd_comb_flash(self, gcmd):
        a = self._args(gcmd)
        tx, rx, path = self._need(gcmd, a, 'TX', 'RX', 'FILE')
        if not self._guard(gcmd)['power']:
            raise gcmd.error("COMB_FLASH: COMB_POWER ON=1 first")
        self.uart = (self._post(gcmd, tx), self._post(gcmd, rx))
        boot = self._post(gcmd, a.get('BOOT'))
        tool = self.flash_cmd[boot is not None]
        path = os.path.join(self.fw_dir, path)
        if not self.simulate:
            if tool is None:
                raise gcmd.error("COMB_FLASH: no flash_command%s in [padsup_link]"
                                 % ('' if boot is not None else '_resident',))
            if not os.path.isfile(path):
                raise gcmd.error("COMB_FLASH: no file %s" % (path,))
        self._settle()
        # J becomes a bare serial line until 7 s of silence. TX/RX are the product's, J's are crossed.
        # Without a BOOT post J holds the product's RX low at power-up, the entry signal of the resident bootloader
        r = self._ask(5., cmd='flash', tx=self.uart[1], rx=self.uart[0],
                      boot=boot)
        if r['ok'] and not self.simulate:
            self.raw = []
            r = self._flash_tool(tool, path)
        if not r['ok']:
            self._fail(gcmd, "COMB_FLASH", r)
    def _flash_tool(self, tool, path):
        # The flasher needs the port for itself
        self._close()
        try:
            with open(self.flash_log, 'wb') as log:
                p = self.flasher = subprocess.Popen(
                    [w.replace('{port}', self.port).replace('{file}', path)
                     for w in shlex.split(tool)],
                    stdout=log, stderr=subprocess.STDOUT)
                end = self.reactor.monotonic() + self.t_flash
                while p.poll() is None and self.reactor.monotonic() < end:
                    self.reactor.pause(self.reactor.monotonic() + .2)
                if p.poll() is None:
                    p.kill()
                p.wait()
            r = {'ok': p.returncode == 0, 'err':
                 'flasher returned %s, see %s' % (p.returncode, self.flash_log)}
        except OSError as e:
            r = {'ok': False, 'err': 'flasher: %s' % (e,), 'dead': True}
        self.flasher = None
        if self.printer.is_shutdown():
            return {'ok': False, 'err': 'Klipper shut down'}
        self._open()
        end = self.reactor.monotonic() + 15.
        done = False
        while self.reactor.monotonic() < end and not self.fault and not done:
            self.reactor.pause(self.reactor.monotonic() + .05)
            done = any(m.get('ev') == 'bridge_end' for m in self.raw)
        self.raw = None
        if self.fault:
            return {'ok': False, 'err': self.fault}
        if not done:
            return {'ok': False, 'err': 'J is still a serial bridge'}
        self.reactor.pause(self.reactor.monotonic() + self.t_boot)
        return r
    def cmd_selftest(self, gcmd):
        name, = self._need(gcmd, self._args(gcmd), 'NAME')
        s = self._guard(gcmd)
        self._settle()
        if self.simulate:
            r = self._ask(cmd='selftest', name=name)
        elif s['cut']:                  # the comb is gone: USB or radio, done by a host program
            r = self._remote('padsup_selftest', 60., name=name)
        elif not s['power'] or self.uart is None:
            r = {'ok': False, 'err': 'needs COMB_POWER ON=1 and COMB_FLASH before', 'dead': True}
        else:
            # J asks the product's test firmware over its serial posts
            r = self._ask(40., cmd='selftest', name=name, tx=self.uart[1],
                          rx=self.uart[0])
        if not r.get('ok'):
            self._fail(gcmd, "SELFTEST %s" % (name,), r)
    def cmd_jc_coupon(self, gcmd):
        self._guard(gcmd, power_off=True)
        self._simple(gcmd, 10., cmd='coupon')

    # ---------------------------------------------------------------- internal commands
    def cmd_jc_clear(self, gcmd):
        if not self.simulate and self.ser is None:
            self._open()
        self.fault = ''
        r = self._ask(cmd='clear')
        gcmd.respond_info("joint controller: %s" % (r.get('err', 'cleared'),))
    def cmd_jc_hello(self, gcmd):
        if not self.simulate and self.ser is None:
            self._open()
        if not self._state()['assembly']:
            self.posts, self.joint, self.uart = {}, None, None
            self.parts, self.align_failed, self.comb_ok = {}, None, False
            self.product = gcmd.get('PRODUCT', '')
        r = self._ask(cmd='status')
        if r['ok'] and r.get('fault'):
            r = {'ok': False, 'err': "fault %s, JC_CLEAR after fixing it" % (r['fault'],)}
        if not r['ok']:
            raise gcmd.error("joint controller: %s" % (r['err'],))
    def cmd_jc_iron(self, gcmd):
        on = gcmd.get_int('ON')
        r = self._ask(cmd='iron', set=self.iron_temp if on else 0)
        if not r['ok']:
            raise gcmd.error("iron: %s" % (r['err'],))
        if on:
            self._set(heat=1)
    def cmd_jc_cold(self, gcmd):
        # The heater is off already. J's reading assumes a 40 C cold end (est), so it cannot tell below about 45
        t = gcmd.get_float('T', minval=45., maxval=100.)
        if self.simulate:
            return
        end = self.reactor.monotonic() + self.t_cool
        while True:
            r = self._ask(cmd='status')
            if r['ok'] and r.get('fault'):
                r = {'ok': False, 'err': "iron fault %s" % (r['fault'],)}
            elif r['ok'] and r['t'] <= t:
                return
            elif self.reactor.monotonic() > end:
                r = {'ok': False, 'err': "iron still at %.0f C" % (r.get('t', 0),)}
            if not r['ok']:
                raise gcmd.error("HEAT_OFF WAIT=%.0f: %s" % (t, r['err']))
            self.reactor.pause(self.reactor.monotonic() + 1.)
    def cmd_rock_ok(self, gcmd):
        # Interlock: the needle hits the iron when it rocks with the iron down. Trust the slide's switch, not the servo command
        if self._state()['needle'] and (self.joint is None or any(
                abs(p - q) > .3 for p, q in zip(self._real()[:2], self.joint[1]))):
            raise gcmd.error("NEEDLE_SIDE: the needle is down and not over the joint just made")
        self._settle()
        for i in range(5):
            r = self._ask(cmd='status')
            if not r['ok'] or self.simulate or not r.get('tip'):
                break
            self.reactor.pause(self.reactor.monotonic() + .2)
        if not r['ok'] or r.get('tip'):
            raise gcmd.error("NEEDLE_SIDE: %s" % (
                r.get('err') or "the iron slide is not at its upper stop",))
    def cmd_jc_safe(self, gcmd):
        # Heater and product power off. Never raises: used while cleaning up
        self._set(power=0)
        if self.raw is not None:
            return
        r = self._ask(cmd='abort', even_faulty=True)
        if not r['ok']:
            gcmd.respond_info("joint controller did not confirm heater off: %s"
                              % (r['err'],))

    # ---------------------------------------------------------------- vacuum, vision
    def _vac_cb(self, samples):
        self.kpa = (samples[-1][1] - self.v_zero) * self.v_scale
    def cmd_vacuum_check(self, gcmd):
        self._settle()
        if not self.vac or self.simulate or self.fileout:
            return
        self.reactor.pause(self.reactor.monotonic() + .15)
        if self.kpa > self.v_ok:
            self._fail(gcmd, "VACUUM", {'err': "%.0f kPa %s"
                                        % (self.kpa, gcmd.get('WHEN', ''))})
    def cmd_look_wait(self, gcmd):
        a = self._args(gcmd)
        what, = self._need(gcmd, a, 'WHAT')
        if what not in LOOKS:
            raise gcmd.error("LOOK: WHAT=%s" % ('|'.join(LOOKS[:-1]),))
        need = {'part': 'REF', 'wire': 'WIRE'}.get(what)
        if need:
            self._need(gcmd, a, need)
        self.judged = None
        self.bad = [b for b in self.bad if what == 'comb']      # COMB_CHECK has the matrix result in it
        ref = a.get('REF')
        if what == 'part':
            self.parts.pop(ref, None)
        r = self._look(dict(what=what, ref=ref, wire=a.get('WIRE'), product=self.product,
                            size=self._state()['size'], posts=dict(self.posts),
                            laid=[w for w in self.posts if w != a.get('WIRE')], parts=dict(self.parts)))
        if r['ok'] and what == 'part':
            try:
                p = tuple(float(r[k]) for k in ('dx', 'dy', 'dtheta'))
            except (KeyError, TypeError, ValueError):
                r = {'ok': False, 'err': 'vision gave no position'}
            else:
                if all(math.isfinite(q) for q in p) and abs(p[2]) <= TURN_MAX:
                    self.parts[ref] = p
                    gcmd.respond_info("LOOK part %s: %+.3f %+.3f mm, %+.4f rad" % ((ref,) + p))
                else:
                    r = {'ok': False, 'err': 'vision gave an impossible position %s' % (p,)}
        if not r['ok']:
            self.bad.append("%s: %s" % (' '.join(w for w in (what, ref, a.get('WIRE')) if w), r['err']))
            self.judged = what if r.get('seen') else None
        elif what == 'lid':
            self.scraps = 0             # a product was finished
    def _look(self, job):
        self._settle()
        start = self._pos()
        if self.simulate:
            return self._simulated_camera(job, start)
        r = self._look_once(job, start, 0)
        for n in range(1, AGAIN.get(job['what'], 0) + 1):
            if r['ok'] or not r.get('seen'):        # seen: pictures were judged and refused. Anything else is no reason to look again
                break
            self.gcode.respond_info("LOOK %s %s: %s. Looking again from another place" % (job['what'], job['ref'] or job['wire'] or '', r['err']))
            q = self._look_once(job, start, n)
            if q['ok'] or q.get('seen'):
                r = q
        return r
    def _look_once(self, job, start, again):
        job = dict(job, again=again)
        r = self._remote('padsup_look', self.t_look, step='views', pos=start, **job)
        if not r['ok']:
            return r
        views = r.get('views') or []
        if not views:
            return {'ok': False, 'err': 'the vision service named no view'}
        for n, v in enumerate(views):
            try:
                self._fly(v)
            except self.printer.command_error as e:     # out of reach. Nothing has moved there; go back and say no
                self.printer.lookup_object('gcode_move').reset_last_position()
                r = {'ok': False, 'err': 'view %s: %s' % (v, str(e).split('\n')[0])}
                break
            r = self._remote('padsup_look', self.t_look, step='shot', n=n, pos=self._pos(), **job)
            if not r['ok']:
                break
        else:
            r = self._remote('padsup_look', self.t_look, step='judge', **job)
            if r.get('simulated'):
                self.gcode.respond_info("SIMULATED CAMERA in padsup_look.py, nothing was seen: %s %s" % (job['what'], job['ref'] or job['wire'] or ''))
        self._fly(start)
        return r
    def _fly(self, p):
        # All tools are up: rise, cross, come down. The carriage limits still apply
        z = max(self._pos()[2], p[2], LOOK_Z)
        if math.dist(self._pos(), p) > .005:
            self._run("G90\nG0 Z%.3f F600\nG0 X%.3f Y%.3f F9000\nG0 Z%.3f F600" % (z, p[0], p[1], p[2]))
        self._settle()
    def _simulated_camera(self, job, start):
        # For tests only: no picture is taken and nothing is seen. simulate_fail: look, or a WHAT or REF, makes it fail
        if self.sim_cam is None:
            return {'ok': False, 'err': 'no camera'}
        self.gcode.respond_info("SIMULATED CAMERA, nothing was seen: %s %s" % (
            job['what'], job['ref'] or job['wire'] or ''))
        if job['what'] == 'comb':
            for y in (77., 108.5, 140.):
                self._fly((COMB_X - 32., y, 29.))
            self._fly(start)
        dx, dy, dtheta = self.sim_cam.get(job['ref'], (0., 0., 0.))
        return dict(self._sim({'cmd': 'look', 'name': job['ref'] or job['what'], 'j': 'look_' + job['what']}, None), dx=dx, dy=dy, dtheta=dtheta, seen=True)
    def _remote(self, method, timeout, **kw):
        self.seq += 1
        seq, wh = self.seq, self.printer.lookup_object('webhooks')
        try:
            return self._wait_for(seq, lambda: wh.call_remote_method(
                method, req=seq, **kw), timeout)
        except self.printer.command_error as e:
            e = str(e)
            return {'ok': False, 'err': 'the vision service (padsup_look.py) is not running' if 'Remote method' in e else e}
    def _remote_result(self, web_request):
        req = web_request.get_int('req')
        if req not in self.wait:
            raise web_request.error("padsup: no such request")
        r = {'ok': bool(web_request.get('ok')), 'err': web_request.get_str('err', 'rejected')}
        for k in ('views', 'dx', 'dy', 'dtheta', 'simulated', 'seen'):
            r[k] = web_request.get(k, None)
        self._deliver(req, r)
    def _stale_pause(self):
        # A file runs although Klipper still says paused (new file over a paused one, or M24 instead of RESUME).
        # Klipper then ignores PAUSE, so nothing could stop the job. The PAUSE macro asks for this
        pr = self.printer.lookup_object('pause_resume', None)
        sd = self.printer.lookup_object('virtual_sdcard', None)
        return bool(pr and sd and pr.is_paused and sd.is_active()
                    and not sd.must_pause_work)
    def get_status(self, eventtime):
        return {'stale_pause': self._stale_pause(), 'simulate': self.simulate, 'fault': self.fault,
                'connected': self.simulate or self.ser is not None,
                'vacuum_kpa': round(self.kpa, 1), 'last': self.last,
                'iron_c': self.status.get('t'), 'posts': self.posts,
                'measured': self.parts, 'comb_ok': self.comb_ok}

def load_config(config):
    return PadsupLink(config)
