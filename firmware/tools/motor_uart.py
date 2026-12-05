"""Shared motor UART transport and safety checks; no configuration writes."""
import math
import signal
import time
try:
    import serial
except ImportError:
    serial=None

class Rejected(RuntimeError): pass

WHEEL_CPR = {"left": 899.95, "right": 895.00}
MEAN_WHEEL_CPR = sum(WHEEL_CPR.values()) / len(WHEEL_CPR)


def read_wheel_cpr(link):
    row = link.query("CPR", timeout=.15)
    try:
        if len(row)==4 and row[0]=="CPR" and tuple(map(float,row[2:]))==tuple(WHEEL_CPR.values()):
            return row
    except ValueError:
        pass
    raise RuntimeError("Unexpected per-wheel CPR; update and verify firmware before motor tests")

def signed_delta(a,b): return (a-b+2**31)%2**32-2**31

class EncoderLog:
    def __init__(self):
        self.latest=None; self.received=0
        self.samples=0; self.initialized=False
    def observe(self,fields):
        if not fields or fields[0]!="ENC": return
        if len(fields)!=6: raise RuntimeError("Malformed ENC")
        sample=tuple(int(v) for v in fields[1:])
        if self.latest:
            if sample[0]!=self.latest[0]: raise RuntimeError("ESP reboot")
            if not 0 < (sample[1]-self.latest[1])%2**32 < 2**31:
                raise RuntimeError("ENC sequence not advancing")
            if not 0 < (sample[4]-self.latest[4])%2**32 < 2**31:
                raise RuntimeError("ENC timestamp not advancing")
        self.latest=sample; self.received=time.monotonic(); self.samples+=1

class UART:
    MAX_PENDING_MOTION = 8

    def __init__(self, connection, observer=None):
        self.s = connection
        self.seq = 700000
        self.observer = observer
        self.partial = b""
        self.pending_motion = set()

    def send(self, name, *args):
        motion = name in ("BENCH", "VEL", "FLOOR_PROBE_V1", "FLOOR_PROBE_V2")
        if motion and len(self.pending_motion) >= self.MAX_PENDING_MOTION:
            raise RuntimeError("Too many unconfirmed motor commands; read status or STOP")
        self.seq += 1
        packet = ",".join([name, str(self.seq)] + [str(v) for v in args]) + "\n"
        raw=packet.encode("ascii")
        if self.s.write(raw)!=len(raw): raise OSError("Short UART write")
        seq = str(self.seq)
        if motion:
            self.pending_motion.add(seq)
        self.s.flush()
        if (name == "STOP" and not args) or (name == "ESTOP" and len(args) == 1 and str(args[0]) == "1"):
            self.pending_motion.clear()
        return seq

    def query(self, selector, *args, timeout=2.0):
        if len(args) == 1 and isinstance(args[0], (int, float)):
            timeout = float(args[0])
            args = ()
        if selector == "USB":
            seq = self.send("USB", *args)
        elif selector == "STAT" and not args:
            seq = self.send("GET")
        else:
            seq = self.send("GET", selector, *args)
        return self.wait_reply(selector, seq, timeout)

    def usb_take(self, timeout=2.0):
        seq = self.send("USB", "TAKE")
        reply = self.wait_reply("USB", seq, timeout)
        if len(reply) < 3 or reply[2] not in ("TAKEN", "ALREADY_TAKEN"):
            raise RuntimeError("USB motor ownership denied: " + ",".join(reply[2:]))
        return reply

    def usb_release(self, timeout=2.0):
        seq = self.send("USB", "RELEASE")
        reply = self.wait_reply("USB", seq, timeout)
        if len(reply) < 3 or reply[2] != "RELEASED":
            raise RuntimeError("USB motor release denied: " + ",".join(reply[2:]))
        return reply

    def wait_reply(self, selector, seq, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if b"\n" not in self.partial:
                self.partial += self.s.readline()
            if len(self.partial)>4096: raise RuntimeError("UART receive frame overflow")
            if b"\n" not in self.partial: continue
            line,self.partial=self.partial.split(b"\n",1)
            fields = line.decode("ascii", errors="replace").strip().split(",")
            if self.observer is not None:
                self.observer(fields)
            if len(fields)>=2 and fields[0]=="NACK" and (fields[1]==seq or fields[1] in self.pending_motion):
                self.pending_motion.discard(fields[1])
                raise Rejected(",".join(fields))
            if len(fields) >= 2 and fields[0] == selector and fields[1] == seq:
                # Solicited firmware replies are FIFO, so earlier NACKs have already been read.
                self.pending_motion = {pending for pending in self.pending_motion if int(pending) > int(seq)}
                return fields
        raise TimeoutError(f"No {selector} response (seq={seq})")

    def estop(self):
        self.send("ESTOP", 1)
        time.sleep(0.1)
        tel = self.query("TEL")
        if (len(tel) != 17 or tel[10] != "1" or tel[13] != "0" or
                any(float(tel[i]) != 0 for i in (2, 3, 6, 7))):
            raise RuntimeError("Unable to verify ESP32 ESTOP; disconnect motor power")
        return tel


def telemetry(row, active=False):
    if len(row)!=17 or not all(math.isfinite(float(row[i])) for i in (2,3,4,5,12,15,16)):
        raise RuntimeError("Malformed TEL")
    if active and (row[10:12]!=["0","NONE"] or row[13]!="0"):
        raise RuntimeError("Active fault: "+",".join(row))
    return row

def query_stop_status(link, selector, deadline):
    # Only STOP verification reads retry; motion/heartbeat queries keep their deadlines.
    if selector not in ("TEL", "DIAG"): raise ValueError("Not a STOP status selector")
    for attempt in range(2):
        remaining=deadline-time.monotonic()
        if remaining<=0: raise TimeoutError("STOP verification deadline exceeded")
        try:
            return link.query(selector,timeout=min(.30,remaining))
        except TimeoutError:
            if attempt==1 or time.monotonic()>=deadline: raise


def verify_usb_stop(link, timeout=1.0):
    seq = link.send("STOP")
    reply = link.wait_reply("USB", seq, timeout=timeout)
    if len(reply) < 3 or reply[2] != "STOP_ACK":
        raise RuntimeError("Driver STOP ACK failed: " + ",".join(reply[2:]))
    diag = link.query("DIAG", timeout=timeout)
    if len(diag) < 10 or diag[8:10] != ["1", "0"]:
        raise RuntimeError("DIAG driver STOP unconfirmed: " + ",".join(diag))
    tel = telemetry(link.query("TEL", timeout=timeout))
    if tel[10] != "1" or any(float(tel[i]) != 0 for i in (2, 3, 6, 7)):
        raise RuntimeError("STOP logic/output not latched: " + ",".join(tel))
    return True


def verify_stop(link, timeout=2.0):
    result=dict(command=False,driver_ack=False,mechanical=False,motion_observed=False,error="",fault="UNKNOWN")
    link.stop_result=result
    deadline=time.monotonic()+timeout
    try:
        link.send("ESTOP",1)
        result["command"]=True
        row=telemetry(query_stop_status(link,"TEL",deadline))
        result["fault"]=row[11]
        diag=query_stop_status(link,"DIAG",deadline)
        result["driver_ack"]=len(diag)==12 and diag[8:10]==["1","0"]
        if not result["driver_ack"]:
            raise RuntimeError("Driver STOP ACK failed: "+",".join(diag))
        if row[10]!="1" or any(float(row[i])!=0 for i in (2,3,6,7)):
            raise RuntimeError("STOP logic/output not latched")
        initialize_encoder(link,timeout=max(.01,deadline-time.monotonic()))
        encoder_ready(link.encoder)
        baseline=link.encoder.latest
        quiet_since=None
        quiet_counts=None
        while time.monotonic()<deadline:
            time.sleep(.05)
            if time.monotonic()>=deadline: break
            current=telemetry(query_stop_status(link,"TEL",deadline))
            encoder_ready(link.encoder)
            sample=link.encoder.latest
            if time.monotonic()>=deadline: break
            if current[10]!="1" or any(float(current[i])!=0 for i in (2,3,6,7)):
                raise RuntimeError("Drive resumed after STOP")
            elapsed=(sample[4]-baseline[4])%2**32
            if sample[1]==baseline[1] or elapsed<100: continue
            delta=[abs(signed_delta(sample[i],baseline[i])) for i in (2,3)]
            baseline=sample
            if any(v>2 for v in delta):
                result["motion_observed"]=True
                quiet_since=quiet_counts=None
                continue
            if quiet_since is None: quiet_since=sample[4];quiet_counts=sample[2:4]
            if any(abs(signed_delta(sample[2+i],quiet_counts[i]))>2 for i in range(2)):
                quiet_since=quiet_counts=None;continue
            if (sample[4]-quiet_since)%2**32>=250:
                diag=query_stop_status(link,"DIAG",deadline)
                if len(diag)!=12 or diag[4:7]!=["1","0","0"] or diag[8:10]!=["1","0"]:
                    raise RuntimeError("Driver/control changed during STOP observation")
                result["mechanical"]=True
                return current
        raise RuntimeError("Mechanical STOP not confirmed by encoders within2s")
    except BaseException as exc:
        result["error"]=str(exc) or type(exc).__name__
        raise


def fresh_vin(link):
    row = link.query("VIN", timeout=0.15)
    if (len(row) != 5 or row[3:] != ["1", "0"] or
            not math.isfinite(float(row[2])) or not 8 <= float(row[2]) <= 12.6):
        raise RuntimeError("Invalid fresh VIN: " + ",".join(row))
    return float(row[2])


def initialize_encoder(link, timeout=1.0):
    enc=link.encoder
    if enc.initialized: return
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        # GET is read-only; the common reply reader delivers every interleaved ENC.
        telemetry(link.query("TEL",timeout=min(.15,max(.01,deadline-time.monotonic()))))
        if enc.samples>=3 and time.monotonic()-enc.received<=.25:
            enc.initialized=True
            encoder_ready(enc)
            return
        time.sleep(.01)
    raise RuntimeError("ENC initialization timeout: need3 advancing sequence/timestamp frames")

def encoder_ready(enc):
    if not enc.initialized: raise RuntimeError("ENC stream not initialized")
    if enc.latest is None or time.monotonic() - enc.received > 0.25:
        raise RuntimeError("Missing/stale ENC stream")


def preflight(link, enc):
    stopped = verify_stop(link)
    if stopped[11] not in ("NONE", "STARTUP_ESTOP"):
        raise RuntimeError("Latched fault; inspect before retry: " + stopped[11])
    fw = link.query("FW", timeout=0.15)
    if len(fw) < 5 or fw[2:5] != ["V2_1_BENCH", "1", "2000"] or "PWM210" not in fw[5:]:
        raise RuntimeError("Expected stopped V2_1_BENCH PWM210 firmware")
    stat = link.query("STAT", timeout=0.15)
    if (len(stat) != 19 or stat[5:7] != ["1", "-1"] or
            [float(v) for v in stat[2:5]] != [MEAN_WHEEL_CPR, 0.065, 0.25] or
            any(int(v) not in (-1, 1) for v in stat[7:11])):
        raise RuntimeError("Unexpected geometry/signs; no automatic configuration changes")
    read_wheel_cpr(link)
    pid = link.query("PID", timeout=0.15)
    if len(pid) != 16 or not all(math.isfinite(float(v)) for v in pid[2:]):
        raise RuntimeError("Malformed PID settings")
    if any(not 1 <= float(pid[i]) <= 210 for i in (6, 12)):
        raise RuntimeError("Invalid saved PWM caps")
    fresh_vin(link)
    encoder_ready(enc)
    before = enc.latest
    time.sleep(0.10)
    stopped = telemetry(link.query("TEL", timeout=0.15))
    encoder_ready(enc)
    if (stopped[10:12] not in (["1", "NONE"], ["1", "STARTUP_ESTOP"]) or
            stopped[13] != "0" or enc.latest[1] == before[1] or
            any(abs(signed_delta(enc.latest[2+i], before[2+i])) > 2 for i in range(2))):
        raise RuntimeError("Stopped wheel/encoder confirmation failed")
    return pid


def arm(link):
    link.send("ESTOP", 0)
    row = telemetry(link.query("TEL", timeout=0.15))
    if row[10:12] != ["0", "NONE"] or row[13] != "0":
        raise RuntimeError("E-stop release denied: " + ",".join(row))


def interrupted(signum, frame):
    raise KeyboardInterrupt


def is_usb_port(port):
    if not port:
        return False
    p = str(port).upper()
    return "USB" in p or "ACM" in p or p.startswith("COM")


def validate_port(parser, port):
    if serial is None:
        parser.error("Install pyserial: pip install pyserial")
