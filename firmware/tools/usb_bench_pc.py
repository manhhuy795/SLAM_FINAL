#!/usr/bin/env python3
"""USB wheel bench and one-command physical Motor B diagnostic.

Windows examples (close PlatformIO Serial Monitor first):
  py -m pip install pyserial
  py usb_bench_pc.py --port COM5 status
  py usb_bench_pc.py --port COM5 right 45 800
  py usb_bench_pc.py --port COM5 left 45 800
  py tools/usb_bench_pc.py --port COM5 b-cw 55 800
  py tools/usb_bench_pc.py --port COM5 b-ccw 55 800
  py tools/usb_bench_pc.py --port COM5 pid-left 0.15
  py tools/usb_bench_pc.py --port COM5 pid-right 0.15
"""
import argparse
import math
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("Install pyserial: py -m pip install pyserial")


class Link:
    def __init__(self, port):
        self.port = port
        self.seq = 11000

    def send(self, name, *args):
        self.seq += 1
        sequence = str(self.seq)
        packet = ",".join((name, sequence, *(str(x) for x in args)))
        self.port.write((packet + "\n").encode("ascii"))
        self.port.flush()
        return sequence

    def request(self, name, *args, expect=None, timeout=3.0):
        sequence = self.send(name, *args)
        key = expect or name
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.port.readline().decode("ascii", errors="replace").strip()
            if not line:
                continue
            fields = line.split(",")
            if len(fields) > 1 and fields[0] == key and fields[1] == sequence:
                return fields
            if line.startswith("[ROS FAULT]") or line.startswith("[USB]"):
                print("ESP32:", line)
        raise TimeoutError(f"Timeout waiting {key} for sequence {sequence}")

    def get(self, name):
        return self.request("GET", name, expect=name)


def run_motor_diag(link, args):
    direction = "CW" if args.action == "b-cw" else "CCW"
    print(f"MOTOR_DIAG B {direction} PWM={args.pwm} duration={args.duration_ms}ms", flush=True)
    ack = link.request("MOTOR_DIAG", "B", direction, args.pwm, args.duration_ms,
                       expect="USB", timeout=0.4)
    print(",".join(ack), flush=True)
    if len(ack) != 3 or ack[2] != "MOTOR_DIAG_ACCEPTED":
        if len(ack) >= 5 and ack[2] == "MOTOR_DIAG_REJECTED":
            raise RuntimeError(f"MOTOR_DIAG rejected: {ack[3]} ({ack[4]})")
        raise RuntimeError("MOTOR_DIAG rejected without reason; use firmware with rejection diagnostics")
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        # Read-only status is the USB watchdog heartbeat; never resend the run command.
        status = link.request("GET", "MOTOR_DIAG", expect="MOTOR_DIAG", timeout=0.4)
        print(",".join(status), flush=True)
        if len(status) != 15 or status[3] != "B" or status[4] != direction:
            raise RuntimeError("Malformed MOTOR_DIAG response")
        if status[2] in ("DONE", "FAULT", "ABORTED"):
            if (status[2] != "DONE" or status[11] != "0" or status[12] != "STOP_ACK" or
                    status[13] != "1" or status[14] != "NONE"):
                raise RuntimeError("MOTOR_DIAG did not complete with a confirmed STOP")
            print("PASS: one B run command; DONE, STOP_ACK, ESTOP=1", flush=True)
            return 0
        time.sleep(0.1)
    raise TimeoutError("MOTOR_DIAG did not finish; STOP via USB RELEASE")


def run_pid_test(link, args):
    side = "LEFT" if args.action == "pid-left" else "RIGHT"
    print(f"PID_TEST {side}: target={args.target:g}m/s duration=3000ms", flush=True)
    ack = link.request("PID_TEST", side, f"{args.target:.6f}", expect="USB", timeout=0.4)
    print(",".join(ack), flush=True)
    if len(ack) != 3 or ack[2] != "PID_TEST_ACCEPTED":
        raise RuntimeError("PID_TEST rejected: " + ",".join(ack[2:]))
    print("type,seq,state,side,target,filtered,raw,last_pwm,delta,ticks,elapsed_ms,duration_ms,vin,i2c,stop,estop,fault")
    print("type,seq,side,isr_left,isr_right,raw_total,raw_delta,enc_delta,pid_delta,raw_mps,enc_mps,pid_mps,filtered,pid_pwm,sent_A,sent_B,enc_sign,pid_sign,motor_sign,dt_ms,reference,coast,i2c_A,i2c_B")
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        status = link.request("GET", "PID_TEST", expect="PID_TEST", timeout=0.4)
        print(",".join(status), flush=True)
        if (len(status) != 17 or status[3] != side or
                not math.isclose(float(status[4]), args.target, rel_tol=0, abs_tol=0.00005)):
            raise RuntimeError("Malformed PID_TEST response")
        trace = link.request("GET", "PID_TRACE", expect="PID_TRACE", timeout=0.4)
        print(",".join(trace), flush=True)
        if len(trace) != 24 or trace[2] != side:
            raise RuntimeError("Malformed PID_TRACE response")
        if status[2] in ("DONE", "FAULT", "ABORTED"):
            if (status[2] != "DONE" or status[13] != "0" or status[14] != "STOP_ACK" or
                    status[15] != "1" or status[16] != "NONE"):
                raise RuntimeError("PID_TEST stopped: " + status[16])
            print("PASS: timed PID test DONE, STOP_ACK, ESTOP=1 (inspect speed log)", flush=True)
            return 0
        time.sleep(0.1)
    raise TimeoutError("PID_TEST did not finish")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["status", "left", "right", "b-cw", "b-ccw", "pid-left", "pid-right"])
    parser.add_argument("value", metavar="pwm_or_target", nargs="?")
    parser.add_argument("duration_ms", type=int, nargs="?")
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--wheels-lifted", action="store_true", help="Required for a BENCH request above90")
    args = parser.parse_args()
    diagnostic = args.action in ("b-cw", "b-ccw")
    pid_test = args.action in ("pid-left", "pid-right")
    args.pwm = None

    if pid_test:
        if args.duration_ms is not None:
            parser.error("PID test accepts only a target in m/s; duration is3000ms")
        try:
            args.target = float(args.value) if args.value is not None else 0.06
        except ValueError:
            parser.error("PID target must be a finite number in0.01..0.20m/s")
        if not math.isfinite(args.target) or not 0.01 <= args.target <= 0.20:
            parser.error("PID target must be within0.01..0.20m/s")
    else:
        try:
            args.pwm = int(args.value) if args.value is not None else None
        except ValueError:
            parser.error("PWM must be an integer")
        args.duration_ms = args.duration_ms if args.duration_ms is not None else 800
    if not pid_test and args.action != "status":
        if args.pwm is None or not 1 <= args.pwm <= 210:
            parser.error("PWM must be 1..210")
        if not diagnostic and args.pwm > 90 and not args.wheels_lifted:
            parser.error("BENCH above90 requires --wheels-lifted")
        if not 200 <= args.duration_ms <= 1000:
            parser.error("duration_ms must be 200..1000")
        if diagnostic and (args.pwm not in (55, 70, 85) or args.duration_ms > 800):
            parser.error("MOTOR_DIAG requires PWM 55, 70 or 85 and duration 200..800ms")
    elif not pid_test and args.pwm is not None:
        parser.error("status does not accept PWM or duration")

    # PlatformIO Monitor must be closed because COM ports are exclusive.
    with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=0.2) as port:
        link = Link(port)
        time.sleep(1.0)  # allow optional USB CDC reconnect/reset
        port.reset_input_buffer()
        acquired = False
        try:
            fw = link.get("FW")
            print("Firmware:", ",".join(fw))
            if len(fw) < 5 or fw[2] != "V2_1_BENCH":
                raise RuntimeError("Unexpected firmware; DO NOT run motor")
            if diagnostic and "MOTOR_DIAG" not in fw[5:]:
                raise RuntimeError("Firmware does not advertise MOTOR_DIAG; DO NOT run motor")
            if not pid_test and args.action in ("left", "right") and args.pwm > 90 and "PWM210" not in fw[5:]:
                raise RuntimeError("Firmware does not advertise PWM210; DO NOT run motor")
            if pid_test and "PID_TEST" not in fw[5:]:
                raise RuntimeError("Firmware does not advertise PID_TEST; DO NOT run motor")
            if pid_test and "PID_TARGET" not in fw[5:]:
                raise RuntimeError("Firmware does not advertise PID_TARGET; DO NOT run motor")
            if pid_test and "PID_TRACE" not in fw[5:]:
                raise RuntimeError("Firmware does not advertise PID_TRACE; DO NOT run motor")
            usb = link.request("USB", "STATUS")
            print("USB:", ",".join(usb))
            if args.action == "status":
                print("Bench:", ",".join(link.get("BENCH")))
                if "MOTOR_DIAG" in fw[5:]:
                    print("Motor B:", ",".join(link.get("MOTOR_DIAG")))
                if "PID_TEST" in fw[5:]:
                    print("USB PID:", ",".join(link.get("PID_TEST")))
                print("STAT:", ",".join(link.request("GET", expect="STAT")))
                return 0

            # USB TAKE is allowed only when ESP32 E-stop is already latched.
            take = link.request("USB", "TAKE")
            print("Take:", ",".join(take))
            if len(take) < 3 or take[2] not in ("TAKEN", "ALREADY_TAKEN"):
                raise RuntimeError("USB motor ownership denied: " + ",".join(take[2:]))
            acquired = True
            print("WHEELS LIFTED, READY TO CUT MOTOR POWER")
            if pid_test:
                print("PID config:", ",".join(link.get("PID")), flush=True)
                print("Signs/geometry:", ",".join(link.request("GET", expect="STAT")), flush=True)
                return run_pid_test(link, args)
            if diagnostic:
                return run_motor_diag(link, args)
            side = "L" if args.action == "left" else "R"
            pid = link.get("PID")
            index = 6 if side == "L" else 12
            if len(pid) != 16 or not 1 <= float(pid[index]) <= 210 or args.pwm > float(pid[index]):
                raise RuntimeError("Requested PWM exceeds saved wheel MAXPWM")
            print(f"Request: {side} PWM={args.pwm}, duration={args.duration_ms}ms")
            ack = link.request("BENCH", side, args.pwm, args.duration_ms, expect="USB")
            print("Start:", ",".join(ack))
            if len(ack) < 3 or ack[2] != "BENCH_ACCEPTED":
                raise RuntimeError("Bench rejected; verify VIN and inspect fault")
            deadline = time.monotonic() + 3.0
            last = None
            while time.monotonic() < deadline:
                status = link.get("BENCH")
                last = status
                # BENCH,seq,state,side,pwm,requested,elapsed,ticks,avg,max,vin,estop,fault
                if len(status) != 13:
                    raise RuntimeError("Malformed BENCH response")
                print(f"State={status[2]} ticks={status[7]} "
                      f"avg={status[8]} max={status[9]} "
                      f"VIN={status[10]} ESTOP={status[11]} fault={status[12]}")
                if status[2] in ("DONE", "FAULT", "ABORTED"):
                    break
                time.sleep(0.15)
            if last is None or last[2] != "DONE" or last[11] != "1" or last[12] != "NONE":
                raise RuntimeError("Bench did not complete safely")
            print("PASS: BENCH DONE and ESTOP latched")
            return 0
        finally:
            if acquired:
                try:
                    if diagnostic or pid_test:
                        print("Stop:", ",".join(link.request("STOP", expect="USB", timeout=0.4)))
                        selector = "PID_TEST" if pid_test else "MOTOR_DIAG"
                        print("Final:", ",".join(link.request("GET", selector,
                                                               expect=selector, timeout=0.4)))
                        if pid_test:
                            print("Final trace:", ",".join(link.request("GET", "PID_TRACE", expect="PID_TRACE", timeout=0.4)))
                    print("Release:", ",".join(link.request("USB", "RELEASE", timeout=2)))
                except Exception as err:
                    print("WARNING: USB release not confirmed:", err, file=sys.stderr)
                    print("CUT MOTOR POWER MANUALLY", file=sys.stderr)
                    raise RuntimeError("STOP/USB release unconfirmed") from err


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, TimeoutError, serial.SerialException) as error:
        print("ERROR:", error, file=sys.stderr)
        print("If motor state is uncertain, CUT MOTOR POWER MANUALLY", file=sys.stderr)
        sys.exit(2)
