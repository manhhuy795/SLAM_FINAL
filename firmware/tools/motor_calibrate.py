#!/usr/bin/env python3
"""One selected motor calibration scenario; offline reports never open UART."""
import argparse
import csv
from itertools import groupby
import json
import math
from pathlib import Path
import signal
import statistics
import sys
import time
from motor_uart import (UART, Rejected, serial, EncoderLog, arm, encoder_ready, preflight, WHEEL_CPR, read_wheel_cpr,
                        interrupted, validate_port, verify_stop, verify_usb_stop, telemetry, signed_delta, fresh_vin, initialize_encoder, is_usb_port)

BENCH_FIELDS = ("host_s", "side", "pwm_command", "requested_ms", "state", "elapsed_ms",
                "ticks", "avg_mps", "max_mps", "vin", "estop", "fault", "i2c",
                "enc_left", "enc_right", "instant_mps", "filtered_mps", "threshold_mps",
                "sample_delta", "sample_dt_ms", "sent_a", "sent_b")

SUPPORTED_CFG_KEYS = (
    "KP", "KI", "KD", "MINPWM", "MAXPWM", "KV",
    "L_KP", "L_KI", "L_KD", "L_MINPWM", "L_MAXPWM", "L_KV",
    "R_KP", "R_KI", "R_KD", "R_MINPWM", "R_MAXPWM", "R_KV",
    "FILTER_MS", "SLEW",
)



def run_pwm(link, enc, side, pwm, duration_ms, writer, flush):
    pid = preflight(link, enc)
    if pwm not in (45, 50, 60, 75, 90) or not 200 <= duration_ms <= 800:
        raise RuntimeError("Only PWM45/50/60/75/90 and 200..800ms are authorized")
    index = 0 if side == "left" else 1
    if pwm > float(pid[6 + 6 * index]):
        raise RuntimeError("PWM exceeds saved cap; no CFG sent")
    initial = enc.latest
    arm(link)
    link.send("BENCH", "L" if index == 0 else "R", pwm, duration_ms)
    start = time.monotonic()
    progress=[]
    confirming_stop=False
    while time.monotonic() - start < duration_ms / 1000 + 0.4:
        row = link.query("BENCH", timeout=0.15)  # Also the firmware's 500ms bench heartbeat.
        tel = telemetry(link.query("TEL", timeout=0.15))
        encoder_ready(enc)
        if len(row) != 13:
            raise RuntimeError("Malformed BENCH response")
        link.bench_result=dict(side=side,pwm=pwm,ticks=row[7],root_fault=row[12],instant="UNKNOWN",filtered="UNKNOWN",threshold=.30)
        try:
            trace=link.query("BENCH_TRACE",timeout=.15)
            if len(trace)!=16: raise RuntimeError("Malformed BENCH_TRACE")
            link.bench_result.update(instant=trace[7],filtered=trace[8],threshold=trace[10],
                                     delta=trace[5],dt_ms=trace[6],sent_a=trace[12],sent_b=trace[13])
        except Exception:
            if row[12]=="NONE": raise
            trace=["UNKNOWN"]*16
        values = [float(row[i]) for i in (8, 9, 10)]
        if not all(math.isfinite(v) for v in values):
            raise RuntimeError("Non-finite BENCH data")
        writer.writerow((time.monotonic() - start, side, pwm, duration_ms, row[2], row[6],
                         row[7], *row[8:11], row[11], row[12], tel[13], *enc.latest[2:4], trace[7],trace[8],trace[10],trace[5],trace[6],trace[12],trace[13]))
        flush()
        if (row[3] != ("L" if index == 0 else "R") or int(row[4]) != pwm or
                int(row[5]) != duration_ms or row[12] != "NONE" or tel[11] != "NONE" or
                tel[13] != "0" or not 8 <= values[2] <= 12.6 or values[1] > 0.30 or
                int(row[7]) < -5):
            raise RuntimeError("BENCH fault/mismatch: " + json.dumps(link.bench_result))
        if abs(signed_delta(enc.latest[3 - index], initial[3 - index])) > 5:
            raise RuntimeError("Unselected wheel encoder moved")
        progress.append((int(row[6]),int(row[7])))
        if row[2] == "DONE":
            if int(row[7]) == 0:
                link.bench_result["root_fault"] = "NOT_STARTED"
                raise RuntimeError("NOT_STARTED: no encoder ticks at selected PWM")
            advances=[b[1]-a[1] for a,b in zip(progress,progress[1:]) if b[0]>a[0]]
            first=next((t for t,n in progress if n>2),duration_ms)
            if first>300 or len(advances)<4 or any(n<=0 for n in advances[-4:]):
                raise RuntimeError("Startup/sustained motion not established")
            if (row[11] != "1" or int(row[7]) <= 0 or
                    not duration_ms <= int(row[6]) <= duration_ms + 400):
                raise RuntimeError("No encoder progress or STOP unconfirmed")
            if verify_stop(link)[11] != "NONE":
                raise RuntimeError("Fault during STOP verification")
            fresh_vin(link)
            print(f"DATA PASS: {side} PWM{pwm}, ticks={row[7]}, avg={row[8]}m/s")
            return int(row[7])
        if confirming_stop:
            raise RuntimeError("BENCH stopped without confirmed DONE: " + ",".join(row))
        if row[2] == "ACTIVE" and row[11] == "0" and tel[10] == "1":
            # BENCH and TEL are separate snapshots; completion may fall between them.
            # Confirm once, within the existing deadline; E-stop alone is never PASS.
            confirming_stop=True
            continue
        if row[2] != "ACTIVE" or row[11] != "0" or tel[10] != "0":
            raise RuntimeError("BENCH stopped early: " + ",".join(row))
        time.sleep(0.05)
    raise TimeoutError("BENCH deadline exceeded")

FIELDS = ("time_s", "esp_ms", "phase", "side", "target", "filtered", "raw",
          "pwm_logical", "encoder", "delta", "vin", "estop", "fault", "i2c",
          "kp", "ki", "kd", "min_pwm", "max_pwm", "kv", "filter_ms", "slew")
ENC_FIELDS = ("enc_seq", "enc_esp_ms")


def record(link, enc, side, target, seconds, phase, writer, flush):
    if phase == "mixed" and side != "both":
        raise ValueError("Mixed capture requires both wheels")
    pid = preflight(link, enc)
    wheels = (0, 1) if side == "both" else ((0,) if side == "left" else (1,))
    for i in wheels:
        ki, kd = float(pid[3 + 6 * i]), float(pid[4 + 6 * i])
        p_only = phase == "p-only" or (phase == "mixed" and i == 0)
        if kd != 0 or (ki != 0 if p_only else ki <= 0):
            raise RuntimeError("Saved gains do not match requested capture mode")
    targets = [target if i in wheels else 0 for i in range(2)]
    initial = enc.latest
    arm(link)
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        link.send("VEL", *targets)
        row = telemetry(link.query("TEL", timeout=0.15))
        encoder_ready(enc)
        age = time.monotonic() - start
        # TEL and ENC are independent snapshots; retain each ESP timestamp.
        for i in wheels:
            writer.writerow((age, row[14], phase, ("left", "right")[i], target,
                             row[4+i], row[15+i], row[6+i], enc.latest[2+i], row[8+i],
                             *row[12:13], *row[10:12], row[13],
                             *pid[2+6*i:8+6*i], *pid[14:16], enc.latest[1], enc.latest[4]))
        flush()
        if row[10:12] != ["0", "NONE"] or row[13] != "0" or not 8 <= float(row[12]) <= 12.6:
            raise RuntimeError("PI stopped/faulted: " + ",".join(row))
        if any(abs(float(row[2+i])-targets[i]) > 0.00001 for i in range(2)):
            raise RuntimeError("Velocity target mismatch")
        for i in range(2):
            if not 0 <= int(row[6+i]) <= float(pid[6+6*i]):
                raise RuntimeError("PWM outside saved limits")
            if i not in wheels and (int(row[6+i]) != 0 or
                    abs(signed_delta(enc.latest[2+i], initial[2+i])) > 5):
                raise RuntimeError("Unselected wheel moved")
            if i in wheels and (float(row[15+i]) < -0.02 or
                    abs(float(row[15+i])) > max(0.12, 2 * target)):
                raise RuntimeError("Encoder direction/overspeed")
        time.sleep(min(0.05, max(0, seconds - (time.monotonic()-start))))
    if verify_stop(link)[11] != "NONE":
        raise RuntimeError("Fault during STOP verification")
    print("Capture complete; analyze CSV before changing gains")


def both_cal_vel_session(link, enc, directory, production=False, watchdog=False):
    fields=(*FIELDS,*ENC_FIELDS,"control_stage","integral_pwm","overspeed_coast","uart_detail")
    output=None
    run_seq=None
    try:
        baseline=preflight(link, enc)
        if any(float(baseline[i])<60 for i in (6,12)):
            raise RuntimeError("Saved PWM limit below START60")
        if len(link.query("CAL_VEL",timeout=.15))!=24:
            raise RuntimeError("Update firmware for calibrated VEL mode")
        if len(link.query("CAL_TRACE",timeout=.15))!=8:
            raise RuntimeError("Update firmware for calibrated VEL START diagnostics")
        path,output=output_file(directory,"production_vel010_ram" if production else "both_vel010_ram")
        raw_writer=csv.writer(output)
        raw_writer.writerow([*fields,"event","stop_command","driver_ack","mechanical_stop"])
        writer=EvidenceWriter(raw_writer)
        print("CSV:",path)
        if production:
            run_seq=link.send("ESTOP",0,"PROD")
        else:
            arm(link)
            run_seq=link.send("CAL_VEL")
        if link.query("CAL_VEL",timeout=.15)[2]!="READY":
            raise RuntimeError("Calibrated VEL opt-in denied")
        start=time.monotonic()
        link.send("VEL",.10,.10)
        last_heartbeat=time.monotonic()
        observed_timeout=None
        last_age=0
        stop_requested=False
        while time.monotonic()-start<3.4:
            if production and not watchdog and not stop_requested and time.monotonic()-start>=2.4:
                link.send("STOP")
                stop_requested=True
            row=link.query("CAL_VEL",timeout=.15)
            encoder_ready(enc)
            if len(row)!=24:raise RuntimeError("Malformed CAL_VEL status")
            state,age=row[2],int(row[3])
            expected_fault="CMD_TIMEOUT_500MS" if watchdog else "NONE"
            if production and ((watchdog and state=="FAULT" and row[5]==expected_fault) or
                               (stop_requested and state=="ABORTED" and row[5]=="NONE")):
                if (row[4]!="1" or row[8]!="1" or row[7]!="0" or
                        row[9]!="FEEDBACK" or row[16]!="FEEDBACK"):
                    raise RuntimeError("Production VEL final STOP or feedback unconfirmed")
                if watchdog:
                    observed_timeout=time.monotonic()-last_heartbeat
                    if not .45<=observed_timeout<=.75:
                        raise RuntimeError(f"Watchdog outside host observation window: {observed_timeout:.3f} s")
                break
            if row[5]!="NONE" or row[7]!="0" or not 8<=float(row[6])<=12.6:
                raise RuntimeError("CAL_VEL fault: "+",".join(row))
            if state=="DONE" and not production:
                if row[4]!="1" or row[8]!="1" or age<3000 or row[9]!=row[16] or row[9]!="FEEDBACK":
                    raise RuntimeError("CAL_VEL completion or STOP ACK unconfirmed")
                break
            if state!="ACTIVE" or row[4]!="0":raise RuntimeError("CAL_VEL stopped early: "+",".join(row))
            if age>last_age:
                for i,side in enumerate(("left","right")):
                    stage,raw,filtered,pwm,delta,integral,coast=row[9+7*i:16+7*i]
                    cap=(36,45)[i] if stage=="FEEDBACK" else 60
                    if (stage not in ("START","TRIM","FEEDBACK") or not 0<int(pwm)<=cap or coast!="0" or
                        not all(math.isfinite(float(v)) for v in (raw,filtered,integral)) or not -.02<=float(raw)<=.30):
                        raise RuntimeError("Invalid calibrated VEL sample: "+",".join(row))
                    writer.writerow((age*.001,row[23],"pi",side,.10,filtered,raw,pwm,enc.latest[2+i],delta,
                                     row[6],row[4],row[5],row[7],65,35,0,(33,38)[i],cap,0,*baseline[14:16],
                                     enc.latest[1],enc.latest[4],stage,integral,coast,"NONE"))
                output.flush()
                last_age=age
            heartbeat_until=(.8 if watchdog else 2.4) if production else 2.75
            if (not stop_requested and age<heartbeat_until*1000 and time.monotonic()-start<heartbeat_until):
                link.send("VEL",.10,.10)
                last_heartbeat=time.monotonic()
            time.sleep(.02)
        else:
            raise TimeoutError("Calibrated VEL host deadline exceeded")
        if verify_stop(link)[11]!=expected_fault:raise RuntimeError("CAL_VEL STOP fault")
        if link.query("PID",timeout=.15)[2:]!=baseline[2:]:raise RuntimeError("RAM rollback not confirmed")
        if watchdog:
            meta=link.query("CAL_TRACE",timeout=.15)
            if len(meta)!=8 or meta[3]!=run_seq or meta[5]!=expected_fault or meta[7]!="1":
                raise RuntimeError("Watchdog trace or final driver STOP ACK unconfirmed")
            row=[""]*len(fields)
            row[fields.index("fault")]=expected_fault
            row[fields.index("esp_ms")]=meta[6]
            row[fields.index("uart_detail")]=",".join(meta)
            raw_writer.writerow([*row,"WATCHDOG_STOP",1,1,1])
        else:writer.confirm()
        output.flush()
        if watchdog:
            print(json.dumps({"result":"PASS","fault":expected_fault,"host_observed_timeout_s":observed_timeout,
                              "stop":link.stop_result}))
            return 0
        with path.open(newline="",encoding="utf-8") as source:
            report=analyze(list(csv.DictReader(source)))
        print(json.dumps(report,indent=2))
        return 0 if set(report)=={"left","right"} and all(r["data_pass"] for r in report.values()) else 1
    except BaseException as exc:
        cleanup_preserving(link,exc)
        root=None
        if output is not None:
            fault_ms=""
            if run_seq is not None:
                try:
                    meta=link.query("CAL_TRACE",timeout=.15)
                    if len(meta)!=8 or meta[2]!="META" or meta[3]!=run_seq or not 0<=int(meta[4])<=32:
                        raise RuntimeError("CAL_TRACE session mismatch")
                    if meta[5]!="NONE":root,fault_ms=meta[5],meta[6]
                    for index in range(int(meta[4])):
                        seq=link.send("GET","CAL_TRACE",index)
                        trace=link.wait_reply("CAL_TRACE",seq,timeout=.15)
                        if len(trace)!=16 or trace[2:5]!=["ROW",run_seq,str(index)] or trace[6] not in ("L","R"):
                            raise RuntimeError("Malformed CAL_TRACE row")
                        sample=dict(time_s=int(trace[10])*.001,esp_ms=trace[8],phase="pi",
                                    side="left" if trace[6]=="L" else "right",target=.10,raw=trace[12],
                                    pwm_logical=abs(int(trace[13])),delta=trace[11],i2c=trace[15],
                                    control_stage=trace[7],fault=root or "NONE",uart_detail=",".join(trace))
                        raw_writer.writerow([*(sample.get(key,"") for key in fields),"TRACE_"+trace[5],0,0,0])
                except (OSError,RuntimeError,ValueError) as trace_error:
                    exc.add_note(f"CAL_TRACE read: {trace_error}")
            row=[""]*len(fields)
            row[fields.index("fault")]=root or str(exc) or type(exc).__name__
            row[fields.index("esp_ms")]=fault_ms
            row[fields.index("uart_detail")]=str(exc) or type(exc).__name__
            stop=getattr(link,"stop_result",{})
            raw_writer.writerow([*row,"ERROR",int(stop.get("command",False)),int(stop.get("driver_ack",False)),int(stop.get("mechanical",False))])
            output.flush()
        if root:
            failure=RuntimeError(root)
            for note in getattr(exc,"__notes__",()):failure.add_note(note)
            raise failure from exc
        raise
    finally:
        if output is not None:output.close()


def analyze(rows):
    if not rows or not any(r.get("event")=="STOP" and
        [r.get(k) for k in ("stop_command","driver_ack","mechanical_stop")]==["1","1","1"] for r in rows):
        raise ValueError("Missing STOP/driver ACK/mechanical confirmation")
    if any(r.get("fault")!="NONE" for r in rows): raise ValueError("Fault in CSV")
    rows=[r for r in rows if r.get("event")=="sample"]
    if any(any(v is None or v=="" for v in r.values()) for r in rows): raise ValueError("Incomplete CSV")
    if any(float(r["raw"]) < -.02 for r in rows): raise ValueError("Wrong direction")
    if not rows:
        raise ValueError("Empty capture")
    if any(r["phase"] == "mixed" for r in rows):
        if {r["side"] for r in rows} != {"left", "right"} or any(r["phase"] != "mixed" for r in rows):
            raise ValueError("Mixed capture requires both P-only LEFT and PI RIGHT evidence")
    results = {}
    for side in sorted({r["side"] for r in rows}):
        group = [r for r in rows if r["side"] == side]
        if any(r["fault"] != "NONE" or r["estop"] != "0" or r["i2c"] != "0" for r in group):
            raise ValueError("Capture contains a fault/STOP; do not tune from it")
        times = [float(r["time_s"]) for r in group]
        speeds = [float(r["filtered"]) for r in group]
        raw = [float(r["raw"]) for r in group]
        target = float(group[0]["target"])
        if (not all(math.isfinite(v) for v in times + speeds + raw + [target]) or
                target not in (0.06, 0.10, 0.15) or len(group) < 20 or times[-1] < 2 or
                any(b <= a or b-a > 0.25 for a,b in zip(times,times[1:])) or
                any(float(r["target"]) != target for r in group) or
                any(r["phase"] != group[0]["phase"] for r in group)):
            raise ValueError("Insufficient/inconsistent step capture")
        tail = [v for t,v in zip(times,speeds) if t >= times[-1]-1]
        mean = statistics.mean(tail)
        band = max(0.005, 0.10 * target)
        settling = next((t for j,t in enumerate(times) if times[-1]-t >= 0.5 and
                         all(abs(v-target) <= band for v in speeds[j:])), None)
        overshoot = max(0, max(raw)-target) / target * 100
        ripple = max(tail)-min(tail)
        results[side] = dict(target=target, steady_mean=mean, steady_error=mean-target, steady_error_pct=(mean-target)/target*100,
                             overshoot_raw_pct=overshoot,
                             overshoot_filtered_pct=max(0,max(speeds)-target)/target*100,
                             settling_s=settling, tail_peak_to_peak=ripple,
                             tail_std=statistics.pstdev(tail),
                             data_pass=(abs(mean-target) <= 0.1*target and
                                        overshoot <= 25 and ripple <= 0.04 and settling is not None))
    return results


def check_phase_a_evidence(paths):
    for side,path in zip(("left","right"),paths):
        try:
            with Path(path).open(newline="",encoding="utf-8") as file:
                rows=list(csv.DictReader(file))
            samples=[r for r in rows if r.get("event")=="sample"]
            report=analyze(rows)
            if (set(report)!={side} or report[side]["target"]!=.10 or not report[side]["data_pass"] or
                    {r.get("control_stage") for r in samples}!={"START","FEEDBACK"} or
                    any(r.get("phase")!="pi" or not r.get("profile_frame","").startswith(side.upper()+"_PI_TRIAL,") or
                        float(r.get("encoder_cpr","nan"))!=WHEEL_CPR[side] or
                        [float(r[k]) for k in ("kp","ki","kd","min_pwm","kv","max_pwm")]!=
                        [65,35,0,33 if side=="left" else 38,0,
                         60 if r["control_stage"]=="START" else 36 if side=="left" else 45] for r in samples)):
                raise ValueError("Expected a successful single-wheel PI trial at 0.10 m/s with current CPR")
        except (OSError,ValueError,KeyError,TypeError) as exc:
            raise RuntimeError(f"Phase A {side.upper()} evidence rejected: {exc}") from exc


class EvidenceWriter:
    def __init__(self,writer): self.writer=writer; self.last=None
    def writerow(self,row):
        self.last=list(row);self.writer.writerow([*row,"sample",0,0,0])
    def confirm(self):
        # Whole-scenario STOP evidence only; this writes CSV and never sends UART.
        if self.last is None: raise RuntimeError("No capture data")
        self.writer.writerow([*self.last,"STOP",1,1,1])

def output_file(directory, prefix, ext=".csv"):
    p = Path(directory)
    if p.suffix.lower() in (".csv", ".json"):
        if p.exists():
            raise FileExistsError(f"Target output file already exists: {p}")
        p.parent.mkdir(parents=True, exist_ok=True)
        return p, p.open("x", newline="", encoding="utf-8")
    root = p
    root.mkdir(parents=True, exist_ok=True)
    if not ext.startswith("."):
        ext = "." + ext
    for number in range(100000):
        path = root / f"{prefix}_{time.time_ns()}_{number}{ext}"
        try:
            return path, path.open("x", newline="", encoding="utf-8")
        except FileExistsError:
            continue
    raise RuntimeError("No free capture filename")

def report_capture(rows):
    if not rows: raise ValueError("Empty CSV")
    if "phase_ms" in rows[0]:
        if not set(PROFILE_FIELDS).issubset(rows[0]):raise ValueError("Missing profile columns")
        if any(r.get("fault")!="NONE" or any(v is None or v=="" for v in r.values()) for r in rows):raise ValueError("Fault/incomplete profile CSV")
        if not any(r.get("event")=="STOP" and [r.get(k) for k in ("stop_command","driver_ack","mechanical_stop")]==["1","1","1"] for r in rows):raise ValueError("Missing profile STOP evidence")
        samples=[r for r in rows if r.get("event")=="sample"]
        result=({"result":"INCONCLUSIVE","reason":"STOP reference, output mode unknown; not free coast"}
                 if any(r.get("phase")=="STOP_REF" for r in samples) else
                 assess_pwm_control(samples) if "target_mps" in rows[0] else
                 assess_long_hold(samples) if "sample_at_ms" in rows[0] else assess_hold(samples))
        result["data_pass"]=result["result"]=="PASS"
        return {"profile":result}
    required=set((FIELDS if "target" in rows[0] else BENCH_FIELDS)) | {"event","stop_command","driver_ack","mechanical_stop"}
    if not required.issubset(rows[0]): raise ValueError("Missing CSV columns")
    if not rows or any(r.get("fault")!="NONE" or any(v is None or v=="" for v in r.values()) for r in rows):
        raise ValueError("Fault/incomplete CSV")
    if "target" in rows[0]: return analyze(rows)
    if not any(r.get("event")=="STOP" and [r.get(k) for k in ("stop_command","driver_ack","mechanical_stop")]==["1","1","1"] for r in rows):
        raise ValueError("Missing STOP evidence")
    runs=[r for r in rows if r.get("event")=="sample" and r.get("state")=="DONE"]
    ticks=[int(r["ticks"]) for r in runs]
    valid=bool(ticks) and all(n>0 for n in ticks)
    spread=(max(ticks)-min(ticks))/statistics.mean(ticks)*100 if valid else None
    return {"pwm":dict(repeats=len(runs),tick_spread_pct=spread,
                       data_pass=valid and len(runs)>=3 and spread<=20)}

def cleanup_preserving(link, root, *, report=True):
    try:
        verify_stop(link)
    except BaseException as stop_error:
        if root is None: raise
        root.add_note("STOP cleanup: "+(str(stop_error) or type(stop_error).__name__))
    finally:
        if report:
            print(json.dumps(dict(bench=getattr(link,"bench_result",{}),
                                  stop=getattr(link,"stop_result",{})),default=str),file=sys.stderr)

PROFILE_FIELDS=("host_s","phase","elapsed_ms","phase_ms","pwm_command","ticks","delta",
                "dt_ms","raw_mps","filtered_mps","vin","state","fault","estop","i2c","hold_start_ms")
LONG_COVERAGE_FIELDS=("sample_from_ms","sample_at_ms","coverage_from_ms","coverage_until_ms")
PWM_CONTROL_FIELDS=("target_mps","error_mps","switches","b_acks","max_refresh_gap_ms","max_write_ms","last_timer_ms")
LEFT_TRIM_FIELDS=(*PWM_CONTROL_FIELDS[:3],"a_acks",*PWM_CONTROL_FIELDS[4:])

def assess_hold(rows):
    hold=[r for r in rows if r["phase"]=="HOLD"]
    if not hold: return {"result":"INCONCLUSIVE","reason":"No HOLD samples"}
    if any(r["fault"]!="NONE" or float(r["raw_mps"])<=0 for r in hold):
        return {"result":"FAIL","reason":"Fault or lost forward motion"}
    last=max(float(r["phase_ms"]) for r in hold)
    tail=[r for r in hold if float(r["phase_ms"])>max(150,last-300)]
    if len(tail)<6 or last<500:
        return {"result":"INCONCLUSIVE","reason":"Insufficient settled HOLD samples"}
    times=[float(r["phase_ms"])*.001 for r in tail]
    if any(b-a>.101 or b<=a for a,b in zip(times,times[1:])):
        return {"result":"INCONCLUSIVE","reason":"Gapped HOLD data"}
    speeds=[float(r["raw_mps"]) for r in tail]
    mean=statistics.mean(speeds)
    slope=sum((t-statistics.mean(times))*(v-mean) for t,v in zip(times,speeds))/sum((t-statistics.mean(times))**2 for t in times)
    # Coast itself can have a flat short tail: this is evidence, not proof of powered sustaining.
    relative=abs(slope)*(times[-1]-times[0])/mean
    early=[r for r in hold if 150<=float(r["phase_ms"])<=250]
    early_mean=statistics.mean(float(r["raw_mps"]) for r in early) if len(early)>=3 else mean
    # Offline short HOLD captures may omit the side; use the larger of the two tick quanta.
    quantum=math.pi*.065/min(WHEEL_CPR.values())/.05
    powered_evidence=len(early)>=3 and mean-early_mean>max(.20*early_mean,4*quantum)
    if relative<=.10 and powered_evidence:
        return {"result":"PASS","reason":"Resolved positive acceleration after kick transient, then stable HOLD; assumes no external wheel force",
                "hold_mean_mps":mean,"slope_mps2":slope,"relative_tail_change":relative}
    return {"result":"INCONCLUSIVE","reason":("HOLD still accelerating/decelerating" if relative>.10 else
            "Short HOLD is stable but inertia is not excluded; independent coast/load evidence required"),
            "hold_mean_mps":mean,"slope_mps2":slope,"relative_tail_change":relative,
            "continuous":True,"stable_short_window":relative<=.10}

def covered_hold(rows):
    tail=[]
    for r in rows:
        if r["phase"]!="HOLD":continue
        start,end,lo,hi=(int(r[k]) for k in LONG_COVERAGE_FIELDS)
        if not (0<=lo<=start<end<=hi and end-start==int(r["dt_ms"])):
            continue
        if tail and start!=int(tail[-1]["sample_at_ms"]):
            tail=[]
        tail.append(r)
    return tail

def long_hold_window(rows,hold_ms):
    tail=covered_hold(rows)
    if not tail:return []
    if hold_ms==3000:
        start=int(tail[-1]["hold_start_ms"])
        return [r for r in tail if int(r["sample_from_ms"])>=start+2000 and int(r["sample_at_ms"])<=start+3000]
    last=int(tail[-1]["sample_at_ms"])
    return [r for r in tail if int(r["sample_at_ms"])>last-800]

def assess_long_hold(rows,hold_ms=1500):
    if any(r["fault"]!="NONE" or int(r["i2c"]) or
           not 0<float(r["raw_mps"])<=.30 or not math.isfinite(float(r["filtered_mps"]))
           for r in rows if r["phase"]=="HOLD"):
        return {"result":"FAIL","reason":"Fault, invalid speed or lost forward motion"}
    tail=long_hold_window(rows,hold_ms)
    if not tail or int(tail[-1]["sample_at_ms"])-int(tail[-1]["hold_start_ms"])<(2920 if hold_ms==3000 else 1300):
        return {"result":"INCONCLUSIVE","reason":"No late HOLD samples with I2C timer coverage"}
    last=int(tail[-1]["sample_at_ms"])
    times=[int(r["sample_at_ms"])*.001 for r in tail]
    covered=last-int(tail[0]["sample_from_ms"])
    if hold_ms==3000 and (len(times)<17 or covered<850):
        return {"result":"INCONCLUSIVE","reason":"Need 850 ms of contiguous powered data in the final HOLD second"}
    if hold_ms!=3000 and (len(times)<14 or last-int(tail[0]["sample_at_ms"])<700):
        return {"result":"INCONCLUSIVE","reason":"Need 700 ms of contiguous late HOLD data"}
    speeds=[float(r["raw_mps"]) for r in tail]
    mean=statistics.mean(speeds);center=statistics.mean(times)
    slope=sum((t-center)*(v-mean) for t,v in zip(times,speeds))/sum((t-center)**2 for t in times)
    sd=statistics.pstdev(speeds);peak=max(speeds)-min(speeds)
    stable=abs(slope)<=.02 and sd<=.008 and peak<=.025
    return {"result":"PASS" if stable else "INCONCLUSIVE",
            "reason":"Stable within limits" if stable else "Late speed not stable within limits",
            "samples":len(tail),"covered_ms":covered,"mean_mps":mean,"slope_mps2":slope,"stddev_mps":sd,"peak_to_peak_mps":peak,
            "coverage":"I2C timing estimate; electrical output not verified"}

def assess_pwm_control(rows):
    result=assess_long_hold(rows)
    start=[float(r["raw_mps"]) for r in rows if r["phase"]=="START" and
           r["fault"]=="NONE" and not int(r["i2c"]) and int(r["dt_ms"])>0 and
           int(r["delta"])>0 and 0<float(r["raw_mps"])<=.30]
    peak=max(start,default=None)
    result.update(start_peak_raw_mps=peak,start_overshoot_pct=None if peak is None else max(0,(peak/.10-1)*100))
    if result["result"]=="FAIL":return result
    samples=covered_hold(rows)
    if len(samples)<2:return result
    target=.10
    ages=[int(r["sample_at_ms"]) for r in samples]
    speeds=[float(r["raw_mps"]) for r in samples]
    switches=int(samples[-1]["switches"])-int(samples[0]["switches"])
    overshoot=max(0,(max(speeds)/target-1)*100)
    within=[abs(v-target)<=.010000001 for v in speeds]
    first_settled=max((i+1 for i,ok in enumerate(within) if not ok),default=0)
    settling=(ages[first_settled]-int(samples[0]["hold_start_ms"]))/1000 if (
        first_settled<len(ages) and ages[-1]-ages[first_settled]>=500) else None
    result.update(overshoot_pct=overshoot,settling_s=settling,switches_in_coverage=switches,
                  switching_hz=1000*switches/(ages[-1]-ages[0]))
    if "mean_mps" in result:
        error=(result["mean_mps"]/target-1)*100
        result["mean_error_pct"]=error
        if result["result"]=="PASS" and (abs(error)>10.000001 or overshoot>25 or settling is None):
            result.update(result="INCONCLUSIVE",reason="Target tracking limits not met")
    result["tracking_result"]=result["result"]
    if peak is not None and peak>.125:
        result.update(result="FAIL",reason="START overshoot exceeds 25%")
    elif peak is None and result["result"]=="PASS":
        result.update(result="INCONCLUSIVE",reason="Missing valid START samples")
    return result

def long_hold_selector(hold_pwm,right,pwm_control,first_trim):
    if first_trim:
        return "BENCH_TRIM38_FIRST" if right else "BENCH_L60_TRIM38_FIRST"
    if pwm_control:
        return "BENCH_PWM3839"
    if not right:
        return "BENCH_PROFILE_L35_LONG"
    return "BENCH_PROFILE_LONG38" if hold_pwm==38 else "BENCH_PROFILE_LONG"


def run_start_hold(link,enc,outputs,hold_pwm=45,right=False,long_hold=False,pwm_control=False,first_trim=False,sysid=None,hold_ms=1500):
    # Called only after profile_session completes preflight/capability checks.
    start_pwm=60 if right or first_trim else 50
    if sysid=="breakaway":start_pwm=hold_pwm
    selected=1 if right else 0
    capability=("RIGHT_START60_STOP_REF" if hold_pwm==0 else f"RIGHT_START60_HOLD{hold_pwm}") if right else ("START_STOP_REF" if hold_pwm==0 else
        (f"START_HOLD{hold_pwm}" if hold_pwm!=45 else "START_HOLD"))
    if long_hold:capability=f"{'RIGHT' if right else 'LEFT'}_START{start_pwm}_HOLD{hold_pwm}_LONG"
    fields=PROFILE_FIELDS+LONG_COVERAGE_FIELDS if long_hold else PROFILE_FIELDS
    selector=long_hold_selector(hold_pwm,right,pwm_control,first_trim) if long_hold else "BENCH_PROFILE"
    if pwm_control:
        capability=(f"{'RIGHT' if right else 'LEFT'}_START{start_pwm}_TRIM38_FIRST" if first_trim
                    else "RIGHT_PWM3839_CONTROL010")
        fields+=PWM_CONTROL_FIELDS if right else LEFT_TRIM_FIELDS
    if sysid:
        selector="BENCH_SYSID_3S" if hold_ms==3000 else "BENCH_SYSID"
        capability="SYSID_START" if sysid=="breakaway" else "SYSID_HOLD_3S" if hold_ms==3000 else "SYSID_HOLD"
    initial=enc.latest;arm(link)
    link.send("BENCH","R" if right else "L",start_pwm,250 if sysid=="breakaway" else hold_ms+325 if long_hold else 800,capability,
              *((hold_pwm,) if sysid else ()))
    began=time.monotonic();link.profile_began=began;seen=set();rows=[]
    while time.monotonic()-began<(hold_ms*.001+.7 if long_hold else 1.2):
        r=link.query(selector,timeout=.15)
        encoder_ready(enc)
        if len(r)!=len(fields)+1:raise RuntimeError("Malformed BENCH_PROFILE")
        phase=r[3];elapsed=int(r[4]);dt_ms=int(r[9])
        link.bench_result=dict(side="right" if right else "left",pwm=r[6],ticks=r[7],instant=r[10],filtered=r[11],threshold=.30,root_fault=r[13],phase=phase)
        if phase not in ("START","STOP_REF" if hold_pwm==0 else "HOLD"):raise RuntimeError("Invalid phase")
        data=(time.monotonic()-began,phase,elapsed,int(r[5]),int(r[6]),int(r[7]),int(r[8]),dt_ms,
              float(r[10]),float(r[11]),float(r[12]),r[2],r[13],r[14],r[15],int(r[16]))
        if long_hold:data+=tuple(map(int,r[17:21]))
        if pwm_control:
            data+=(*map(float,r[21:23]),*map(int,r[23:]))
            if data[-7]!=.10 or not math.isfinite(data[-6]):raise RuntimeError("Invalid PWM control telemetry")
        row=dict(zip(fields,data))
        allowed_pwm=((start_pwm,hold_pwm) if pwm_control else (start_pwm,)) if phase=="START" else (
            (38,39) if pwm_control and not first_trim else (hold_pwm,))
        if (phase,elapsed) not in seen and dt_ms:
            outputs[phase][0].writerow(data);outputs[phase][1].flush();rows.append(row);seen.add((phase,elapsed))
        if (r[13]!="NONE" or r[15]!="0" or not 8<=row["vin"]<=12.6 or
            not all(math.isfinite(v) for v in (row["raw_mps"],row["filtered_mps"],row["vin"])) or
            abs(row["raw_mps"])>.30 or row["raw_mps"]<-.025 or
             (dt_ms and row["pwm_command"] not in allowed_pwm) or
            abs(signed_delta(enc.latest[3-selected],initial[3-selected]))>5):
            raise RuntimeError("PROFILE fault/mismatch: "+json.dumps(link.bench_result))
        if not dt_ms and r[2]=="ACTIVE":
            time.sleep(.01);continue
        if r[2]=="DONE":
            if sysid=="breakaway":
                if r[14]!="1" or phase!="START" or not 200<=elapsed<=250 or int(r[7])<24 or int(r[8])<3:
                    raise RuntimeError("SysId breakaway completion invalid")
                if verify_stop(link)[11]!="NONE":raise RuntimeError("Profile STOP fault")
                return {"result":"PASS","qualification_ms":elapsed,"pwm":start_pwm}
            hold_start=int(r[16])
            if (r[14]!="1" or phase!=("STOP_REF" if hold_pwm==0 else "HOLD") or
                    not (150 if pwm_control or hold_ms==3000 else 200 if right or sysid else 100)<=hold_start<=250 or
                    not (hold_start+hold_ms<=elapsed<=hold_start+hold_ms+25 if long_hold else hold_start+550<=elapsed<=800)):
                raise RuntimeError("Profile DONE timing/phase invalid")
            if verify_stop(link)[11]!="NONE":raise RuntimeError("Profile STOP fault")
            if hold_pwm==0:
                reference=[v for v in rows if v["phase"]=="STOP_REF"]
                return {"result":"INCONCLUSIVE","capture_result":"COMPLETE","samples":len(reference),
                        "first_raw_mps":reference[0]["raw_mps"] if reference else None,
                        "last_raw_mps":reference[-1]["raw_mps"] if reference else None,
                        "reason":"STOP command reference captured; coast/brake output mode unknown, not a free-inertia baseline"}
            result=assess_pwm_control(rows) if pwm_control else assess_long_hold(rows,hold_ms) if long_hold else assess_hold(rows)
            if long_hold and not right and not first_trim and result["result"]=="PASS" and not any(
                    row["phase"]=="START" and row["raw_mps"]>0 for row in rows):
                result.update(result="INCONCLUSIVE",reason="Missing START encoder evidence")
            if first_trim and result["result"]=="PASS":
                start=[r for r in rows if r["phase"]=="START"]
                if (not start or start[0]["sample_from_ms"]!=0 or start[0]["pwm_command"]!=start_pwm or
                        start[-1]["pwm_command"]!=38 or start[-1]["sample_at_ms"]<hold_start or
                        any(a["sample_at_ms"]!=b["sample_from_ms"] for a,b in zip(start,start[1:]))):
                    result.update(result="INCONCLUSIVE",reason="Incomplete early-trim START evidence")
            if right and not long_hold:
                result["note"]="Lifted-wheel short HOLD evidence only; not PID tuning or proven loaded operation"
            return result
        if r[2]!="ACTIVE" or r[14]!="0":raise RuntimeError("Profile stopped early")
        time.sleep(.01)
    raise TimeoutError("START_HOLD deadline exceeded")

def profile_session(link,enc,directory,hold_pwm=45,right=False,long_hold=False,pwm_control=False,first_trim=False,sysid=None,hold_ms=1500):
    # Preflight before creating either capture; same cleanup/root-fault policy as BENCH.
    outputs={};files=[];root=None
    fields=PROFILE_FIELDS+LONG_COVERAGE_FIELDS if long_hold else PROFILE_FIELDS
    if pwm_control:fields+=PWM_CONTROL_FIELDS if right else LEFT_TRIM_FIELDS
    try:
        if hold_ms!=1500 and (hold_ms!=3000 or sysid!="sustain" or not long_hold):
            raise ValueError("3000 ms HOLD requires SysId sustain")
        allowed=((38,39) if right else (38,) if first_trim else (35,)) if long_hold else ((0,39,45) if right else (0,35,40,45))
        if sysid and not 1<=hold_pwm<=(60 if right else 50):
            raise ValueError("PWM outside SysId side limit")
        if not sysid and hold_pwm not in allowed:
            raise ValueError("Unsupported profile")
        if ((first_trim and not pwm_control) or
                (pwm_control and not ((right or first_trim) and long_hold and hold_pwm==38))):
            raise ValueError("Unsupported PWM control profile")
        pid=preflight(link,enc)
        selected=1 if right else 0
        required_cap=60 if right or first_trim else 50
        if sysid=="breakaway":required_cap=hold_pwm
        if float(pid[6+6*selected])<required_cap:
            raise RuntimeError(f"Saved {'RIGHT' if right else 'LEFT'} cap below{required_cap}; no CFG sent")
        if right:
            stat=link.query("STAT",timeout=.15)
            if len(stat)!=19 or stat[6]!="-1" or stat[10]!="-1":
                raise RuntimeError("RIGHT profile requires motorBSign=-1 and pidRightSign=-1")
        capability=("RIGHT_START60_STOP_REF" if hold_pwm==0 else "R_H39" if hold_pwm in (38,39) else "RIGHT_START60_HOLD45") if right else ("START_STOP_REF" if hold_pwm==0 else
            (f"START_HOLD{hold_pwm}" if hold_pwm!=45 else "START_HOLD"))
        # LEFT trim uses its dedicated GET frame as a capability check; FW is at its size limit.
        if not sysid and (right or not first_trim) and capability not in link.query("FW",timeout=.15)[5:]:
            raise RuntimeError("Update firmware for "+capability)
        if long_hold:
            selector=("BENCH_SYSID_3S" if hold_ms==3000 else "BENCH_SYSID") if sysid else long_hold_selector(hold_pwm,right,pwm_control,first_trim)
            try:
                frame=link.query(selector,timeout=.15)
            except Rejected as exc:
                raise RuntimeError(f"Firmware lacks {selector}: {exc}") from exc
            if len(frame)!=len(fields)+1:
                raise RuntimeError(f"Update firmware for long HOLD{hold_pwm}")
        phases=("START",) if sysid=="breakaway" else ("START","STOP_REF" if hold_pwm==0 else "HOLD")
        for phase in phases:
            prefix=("right_start60_stop_reference_" if hold_pwm==0 else f"right_start60_hold{hold_pwm}_") if right else ("left_start50_stop_reference_" if hold_pwm==0 else f"left_start50_hold{hold_pwm}_")
            if pwm_control:
                prefix=("right_start60_trim38_first_" if right else "left_start60_trim38_first_") if first_trim else "right_pwm38_39_control010_"
            if sysid:prefix=f"sysid_{'right' if right else 'left'}_{sysid}_s{required_cap}_p{hold_pwm}_"
            if hold_ms==3000:prefix+="3s_"
            path,file=output_file(directory,prefix+("long_" if long_hold else "")+phase)
            files.append(file);writer=csv.writer(file)
            writer.writerow([*fields,"event","stop_command","driver_ack","mechanical_stop"])
            outputs[phase]=(EvidenceWriter(writer),file);print("CSV:",path)
        result=run_start_hold(link,enc,outputs,hold_pwm,right=right,long_hold=long_hold,pwm_control=pwm_control,
                              first_trim=first_trim,sysid=sysid,hold_ms=hold_ms)
        for writer,file in outputs.values():writer.confirm();file.flush()
        print(json.dumps(result));return 2 if result["result"]=="INCONCLUSIVE" else (0 if result["result"]=="PASS" else 1)
    except BaseException as exc:
        root=exc
        failure_time=time.monotonic()
        cleanup_preserving(link,root)
        for phase,(writer,file) in outputs.items():
            row=[""]*len(fields)
            row[fields.index("phase")]=phase
            if hasattr(link,"profile_began"):
                row[fields.index("host_s")]=failure_time-link.profile_began
            row[fields.index("fault")]=str(root) or type(root).__name__
            stop=getattr(link,"stop_result",{})
            writer.writer.writerow([*row,"ERROR",int(stop.get("command",False)),int(stop.get("driver_ack",False)),int(stop.get("mechanical",False))]);file.flush()
        raise
    finally:
        for file in files:file.close()

def run_p_trial(link,enc,writer,flush,side,adaptive=False,vel=False,pi_gains=(65,35,33)):
    selected=0 if side=="left" else 1
    start_pwm,offset=(60,pi_gains[2]) if vel else (50,35) if selected==0 else (60,40)
    kp,ki=pi_gains[:2] if vel else (65,0)
    mode="PI" if vel else "P-only"
    feedback_cap=45 if selected else 36 if vel else 50
    capability=f"{side.upper()}_VEL_TRIAL010" if vel else "LEFT_P_ONLY010" if selected==0 else ("R_H40V2" if adaptive else "RIGHT_P_ONLY_START60_010")
    selector=f"{side.upper()}_PI_TRIAL" if vel else "BENCH_PROFILE"
    velocity=(0,.10) if selected else (.10,0)
    initial=enc.latest;arm(link)
    run=link.send("BENCH","L" if selected==0 else "R",start_pwm,3000,capability,*(pi_gains if vel else ()))
    if vel:link.pi_trial_run=run
    trial=link.query("PID",timeout=.15)
    expected=[kp,ki,0,offset,start_pwm,0]
    # RIGHT START uses maximum=60 until qualified, then caps FEEDBACK at45.
    # An initial PID read can race the 200ms handoff; accept either cap here,
    # but verify cap45 during every later FEEDBACK sample below.
    parameters=[float(v) for v in trial[2+6*selected:8+6*selected]] if len(trial)==16 else []
    if selected==1 and not vel and parameters in ([kp,ki,0,offset,feedback_cap,0],expected):
        pass
    elif parameters!=expected:
        stopped=telemetry(link.query("TEL",timeout=.15))
        raise RuntimeError(f"Temporary {side.upper()} {mode} settings not confirmed; fault="+stopped[11])
    start=time.monotonic();seen=set();verified_feedback_pid=None
    if vel:
        print(f"START_TRACE {side.upper()}_VEL_TRIAL run_id={run}",flush=True)
        link.send("VEL",*velocity)
    while time.monotonic()-start<3.4:
        r=link.query(selector,timeout=.15)
        received=time.monotonic()
        if len(r)!=(19 if vel else 17):raise RuntimeError(f"Malformed {side.upper()} {mode} status")
        pi_state=tuple(r[17:]) if vel else ()
        if vel and (not math.isfinite(float(pi_state[0])) or pi_state[1] not in ("0","1")):
            raise RuntimeError(f"Malformed {side.upper()} PI state")
        age=int(r[4]);phase=r[3];raw=float(r[10]);filtered=float(r[11]);pwm=int(r[6])
        link.bench_result=dict(side=side,pwm=pwm,ticks=r[7],root_fault=r[13],instant=raw,filtered=filtered,threshold=.30,phase=phase)
        # Preserve the fault snapshot before validation/cleanup; ENC and profile clocks differ.
        # The selected PID settings must transition to the capped feedback
        # configuration; otherwise the controller can exceed the trial limit.
        if ((selected==1 and not vel) or (vel and verified_feedback_pid is None)) and phase=="HOLD" and r[2]=="ACTIVE":
            feedback_pid=link.query("PID",timeout=.15)
            if len(feedback_pid)!=16 or [float(v) for v in feedback_pid[2+6*selected:8+6*selected]]!=[kp,ki,0,offset,feedback_cap,0]:
                raise RuntimeError(f"{side.upper()} FEEDBACK cap{feedback_cap} not confirmed")
            verified_feedback_pid=feedback_pid
        if (selected==1 or vel) and phase=="HOLD" and r[2]=="DONE" and verified_feedback_pid is None:
            raise RuntimeError(f"{side.upper()} FEEDBACK cap{feedback_cap} never verified during ACTIVE trial")
        if (int(r[9]) and r[2]=="ACTIVE" and age not in seen) or r[13]!="NONE" or r[2] not in ("ACTIVE","DONE"):
            # Report actual active cap45 once verified, not the initial START
            # snapshot (max60); otherwise CSV can misstate FEEDBACK limits.
            logged_pid=(verified_feedback_pid if phase=="HOLD" and verified_feedback_pid is not None else trial)
            writer.writerow((age*.001,enc.latest[4],mode.lower(),side,.10,filtered,raw,pwm,
                             enc.latest[2+selected],r[8],r[12],r[14],r[13],r[15],*logged_pid[2+6*selected:8+6*selected],*logged_pid[14:16],
                             "START" if phase=="START" else "FEEDBACK",received,",".join(r),*pi_state,
                             *((WHEEL_CPR[side],) if vel else ())))
            flush();seen.add(age)
        encoder_ready(enc)
        if (r[13]!="NONE" or r[15]!="0" or (vel and pi_state[1]!="0") or not 8<=float(r[12])<=12.6 or
            not all(math.isfinite(v) for v in (raw,filtered,float(r[12]))) or raw<-.02 or abs(raw)>.30 or
            not 0<=pwm<=(start_pwm if phase=="START" else feedback_cap) or
            ((selected==1 or vel) and phase=="HOLD" and age<(150 if adaptive or vel else 200)) or
            phase not in ("START","HOLD") or
            abs(signed_delta(enc.latest[3-selected],initial[3-selected]))>5):
            raise RuntimeError(f"{side.upper()} {mode} fault: "+json.dumps(link.bench_result))
        if r[2]=="DONE":
            if r[14]!="1" or not 3000<=age<=3200 or phase!="HOLD":raise RuntimeError(f"{side.upper()} {mode} end not confirmed")
            if verify_stop(link)[11]!="NONE":raise RuntimeError(f"{side.upper()} {mode} STOP fault")
            return
        if r[2]!="ACTIVE" or r[14]!="0":raise RuntimeError(f"{side.upper()} {mode} stopped early")
        if vel and age<2750 and received-start<2.75:
            link.send("VEL",*velocity)  # Leave time for automatic STOP without a late VEL.
        time.sleep(.02)
    raise TimeoutError(f"{side.upper()} {mode} host deadline")

def p_trial_session(link,enc,directory,side,adaptive=False,vel=False,pi_gains=(65,35,33)):
    selected=0 if side=="left" else 1
    start_pwm=50 if selected==0 and not vel else 60
    capability="LEFT_P_ONLY010" if selected==0 else ("R_H40V2" if adaptive else "RIGHT_P_ONLY_START60_010")
    output=None;writer=None
    link.pi_trial_run=None
    pi_fields=("integral_pwm","overspeed_coast","encoder_cpr") if vel else ()
    try:
        baseline=preflight(link,enc)
        if float(baseline[6+6*selected])<start_pwm:raise RuntimeError(f"Saved {side.upper()} cap below{start_pwm}")
        if selected==1:
            stat=link.query("STAT",timeout=.15)
            if len(stat)!=19 or stat[6]!="-1" or stat[10]!="-1":
                raise RuntimeError("RIGHT trial requires motorBSign=-1 and pidRightSign=-1; no sign changes")
        if vel:
            if len(link.query(f"{side.upper()}_PI_TRIAL",timeout=.15))!=19:
                raise RuntimeError(f"Update firmware for {side.upper()} PI trial")
            trace=link.query("PI_TRIAL_FAULT",timeout=.15)
            if len(trace)!=19 or trace[2]!="1":raise RuntimeError("Firmware lacks PI trial fault evidence")
        elif capability not in link.query("FW",timeout=.15)[5:]:raise RuntimeError("Update firmware for "+capability)
        path,output=output_file(directory,side+("_vel010_ram" if vel else "_adaptive_p010_ram" if adaptive else "_p010_ram"))
        rawwriter=csv.writer(output);rawwriter.writerow([*FIELDS,"control_stage","received_host_s","profile_frame",*pi_fields,"event","stop_command","driver_ack","mechanical_stop"])
        writer=EvidenceWriter(rawwriter);print("CSV:",path)
        run_p_trial(link,enc,writer,output.flush,side,adaptive=adaptive,vel=vel,pi_gains=pi_gains)
        restored=link.query("PID",timeout=.15)
        if restored[2:]!=baseline[2:]:raise RuntimeError("RAM rollback not confirmed")
        writer.confirm();output.flush()
        with path.open(newline="",encoding="utf-8") as source:report=analyze(list(csv.DictReader(source)))
        print(json.dumps(report,indent=2));return 0 if report[side]["data_pass"] else 1
    except BaseException as exc:
        cleanup_preserving(link,exc,report=not vel)
        root=None
        rollback_confirmed=None
        if writer is not None:
            row=[""]*(len(FIELDS)+3+len(pi_fields))
            if vel and link.pi_trial_run is not None:
                try:
                    fault=link.query("PI_TRIAL_FAULT",timeout=.2)
                    if len(fault)!=19 or fault[2:5]!=["1",link.pi_trial_run,side[0].upper()]:
                        raise RuntimeError("PI fault frame does not belong to this trial")
                    if fault[5]!="NONE":
                        root=fault[5]
                        sample=dict(esp_ms=fault[6],time_s=int(fault[7])*.001,phase="pi",target=.10,raw=fault[13],filtered=fault[14],
                                    pwm_logical=fault[9],delta=fault[11],vin=fault[15],estop=1)
                        for key,value in sample.items():
                            if key in FIELDS:row[FIELDS.index(key)]=value
                        row[len(FIELDS)]=fault[8]
                        row[len(FIELDS)+2]=",".join(fault)
                        row[-3:]=[*fault[16:18],WHEEL_CPR[side]]
                        link.bench_result=dict(side=side,root_fault=root,esp_ms=fault[6],sample_age_ms=fault[7],
                                               phase=fault[8],pwm=fault[9],ticks=fault[10],delta=fault[11],
                                               dt_ms=fault[12],instant=fault[13],filtered=fault[14],uart_error=str(exc))
                except (OSError,RuntimeError,ValueError) as trace_error:
                    exc.add_note(f"PI fault trace: {trace_error}")
            row[FIELDS.index("side")]=side
            row[FIELDS.index("fault")]=root or str(exc) or type(exc).__name__
            row[len(FIELDS)+1]=time.monotonic()
            stop=getattr(link,"stop_result",{})
            writer.writer.writerow([*row,"FIRMWARE_FAULT" if root else "ERROR",int(stop.get("command",False)),int(stop.get("driver_ack",False)),int(stop.get("mechanical",False))]);output.flush()
            if vel:
                try:
                    restored=link.query("PID",timeout=.15)
                    rollback_confirmed=restored[2:]==baseline[2:]
                    if not rollback_confirmed:exc.add_note("RAM rollback not confirmed")
                except (OSError,RuntimeError,ValueError) as rollback_error:
                    exc.add_note(f"RAM rollback read: {rollback_error}")
        if vel:
            print(json.dumps(dict(bench=getattr(link,"bench_result",{}),stop=getattr(link,"stop_result",{}),
                                  rollback_confirmed=rollback_confirmed),default=str),file=sys.stderr)
        if root:
            failure=RuntimeError(root)
            for note in getattr(exc,"__notes__",()):failure.add_note(note)
            raise failure from exc
        raise
    finally:
        if output is not None:output.close()

def acknowledge_fault(link,enc):
    try:
        stopped=verify_stop(link)
        fault=stopped[11]
        if fault not in ("PROFILE_NOT_STARTED","CMD_TIMEOUT_500MS","LEFT_WHEEL_STALL","RIGHT_WHEEL_STALL",
                         "GROUND_LEFT_NO_PROGRESS","GROUND_RIGHT_NO_PROGRESS","GROUND_BREAKAWAY_NO_PROGRESS"):
            raise RuntimeError("Fault is ineligible for manual ACK; got "+fault)
        baseline=link.query("PID",timeout=.3)
        fresh_vin(link)
        seq=link.send("FAULT_ACK",fault)
        reply=link.wait_reply("ACK",seq,timeout=.8)
        if reply!=["ACK",seq,"FAULT_ACK",fault,"ESTOP_1"]:
            raise RuntimeError("Malformed FAULT_ACK response: "+",".join(reply))
        restored=preflight(link,enc) # STOP/encoder/VIN/config verification; never ARM.
        if restored[2:]!=baseline[2:]:raise RuntimeError("PID RAM changed during FAULT_ACK")
        print(",".join(reply))
        print(json.dumps(dict(estop=1,fault="NONE",stop=link.stop_result)))
        return 0
    except BaseException as exc:
        cleanup_preserving(link,exc)
        raise


def read_start_trace(link, profile=None, run_id=None):
    print(",".join(link.query("BUILD",timeout=.3)))
    meta=link.query("START_TRACE",timeout=.3)
    legacy=len(meta)==9 and meta[2:4]==["META","1"] and meta[5] in ("BENCH","BENCH_LEFT","P_ONLY")
    vel=len(meta)==10 and meta[2:4]==["META","2"] and meta[5] in ("LEFT_VEL_TRIAL","RIGHT_VEL_TRIAL")
    if not (legacy or vel) or not 0<=int(meta[6])<=32 or meta[8] not in ("0","1"):
        raise RuntimeError("Malformed START_TRACE metadata")
    if ((profile is not None and meta[5]!=profile) or
            (run_id is not None and int(meta[4])!=run_id)):
        raise RuntimeError("START_TRACE does not match the selected trial")
    if int(meta[6]) and meta[8]!="1":raise RuntimeError("Trace not frozen")
    print(",".join(meta))
    ordinal=None
    for index in range(int(meta[6])):
        seq=link.send("GET","START_TRACE",index)
        row=link.wait_reply("START_TRACE",seq,timeout=.3)
        if (len(row)!=(23 if vel else 19) or row[2]!="ROW" or int(row[3])!=index or row[5:7]!=meta[4:6] or
                (ordinal is not None and int(row[4])!=ordinal+1)):
            raise RuntimeError("Malformed/changed START_TRACE row")
        ordinal=int(row[4]);print(",".join(row))
    if link.query("START_TRACE",timeout=.3)[2:]!=meta[2:]:raise RuntimeError("Trace changed during read")
    return 0


def read_vel_trace(link):
    meta=link.query("VEL_TRACE",timeout=.3)
    if len(meta)!=7 or meta[2:4]!=["META","1"]:
        raise RuntimeError("Malformed VEL_TRACE metadata")
    run,total,count=map(int,meta[4:])
    if count<1 or count!=min(total,128):
        raise RuntimeError("No valid production VEL samples")
    fields=("target_mps","raw_mps","filtered_mps","requested_pwm","acked_mke_pwm",
            "i2c_error","coast","decision","integral_pwm")
    header=["run","ordinal","control_ms",*(f"{side}_{field}" for side in ("left","right") for field in fields)]
    rows=[]
    for index in range(count):
        seq=link.send("GET","VEL_TRACE",index)
        row=link.wait_reply("VEL_TRACE",seq,timeout=.3)
        if len(row)!=24 or row[2:5]!=["ROW",str(run),str(total-count+index)]:
            raise RuntimeError("Malformed/changed VEL_TRACE row")
        rows.append(row[3:])
    if link.query("VEL_TRACE",timeout=.3)[2:]!=meta[2:]:
        raise RuntimeError("VEL_TRACE changed during read")
    writer=csv.writer(sys.stdout,lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return 0


RAM_PI_FIELDS=("raw_mps","filtered_mps","requested_pwm","acked_mke_pwm","i2c_error",
               "ff_pwm","p_pwm","integral_pwm","encoder_delta","stage","raw_alert","prior_mke_pwm",
               "decision","progress_age_ms","lower_pwm","upper_pwm")


def ram_pi_metrics(rows,stop_ms,target):
    report={}
    for side in ("left","right"):
        samples=[r for r in rows if r["side"]==side]
        tail=[r for r in samples if 0<(stop_ms-r["control_ms"])%2**32<=1000]
        handoff=next((i for i,r in enumerate(samples) if r["stage"]=="FEEDBACK"),len(samples))
        start_peak=max((abs(r["raw_mps"]) for r in samples[:handoff]),default=None)
        feedback=samples[handoff:]
        feedback_peak=max((abs(r["raw_mps"]) for r in feedback),default=None)
        over_since=None
        sustained=False
        for r in feedback:
            if r["raw_mps"]>1.25*target:
                if over_since is None:over_since=r["control_ms"]
                sustained|=(r["control_ms"]-over_since)%2**32>=100
            else:over_since=None
        info=dict(tracking_result="INCONCLUSIVE",startup_quality=("POOR" if not feedback or
                  any(r["raw_alert"] in ("WARN","LIMIT","INVALID") for r in samples[:handoff]) else
                  "WARN" if start_peak is not None and start_peak>1.25*target else "GOOD"),
                  startup_raw_peak_mps=start_peak,feedback_raw_peak_mps=feedback_peak,
                  startup_raw_overshoot_pct=None if start_peak is None else max(0,100*(start_peak/target-1)),
                  feedback_raw_overshoot_pct=None if feedback_peak is None else max(0,100*(feedback_peak/target-1)),
                  feedback_overshoot_gt25=feedback_peak is not None and feedback_peak>1.25*target,
                  sustained_feedback_overshoot=sustained,
                  raw_peak_mps=max((abs(r["raw_mps"]) for r in samples),default=None),
                  filtered_peak_mps=max((abs(r["filtered_mps"]) for r in samples),default=None),
                  coast_cycles=sum(r["stage"]=="COAST" for r in samples),
                  coast_entries=sum(r["decision"] in ("ENTER_RAW","ENTER_FILTERED","ENTER_PERSISTENT") for r in samples),
                  restart_attempts=sum(r["decision"]=="RESTART_BEGIN" for r in samples),
                  stall_reason=next((r["decision"] for r in reversed(samples) if r["decision"] in
                                    ("RESTART_TIMEOUT","RESTART_EXHAUSTED","STALL_NO_PROGRESS")),None),
                  raw_warning_ms=[r["control_ms"] for r in samples if r["raw_alert"]=="WARN"])
        report[side]=info
        valid=all(r["i2c_error"]==0 and r["stage"]!="UNSAMPLED" and r["raw_alert"] not in ("INVALID","LIMIT")
                  for r in samples)
        if not valid or len(tail)<18 or (tail[-1]["control_ms"]-tail[0]["control_ms"])%2**32<850:
            info["reason"]="Invalid or insufficient final-second samples";continue
        speed=statistics.mean(r["filtered_mps"] for r in tail)
        pwm=[abs(r["acked_mke_pwm"]) for r in tail]
        error=100*(speed/target-1)
        tracking=abs(error)<=10+1e-9 and not sustained and all(r["raw_mps"]>=-.02 for r in samples) and \
                 all(r["stage"]=="FEEDBACK" and r["acked_mke_pwm"]!=0 for r in tail)
        info.update(tracking_result="PASS" if tracking else "FAIL",tail_mean_mps=speed,tail_error_pct=error,
                    tail_stddev_mps=statistics.pstdev(r["filtered_mps"] for r in tail),
                    tail_pwm_stddev=statistics.pstdev(pwm),tail_pwm_peak_to_peak=max(pwm)-min(pwm))
    return report


def ram_pi_session(link,enc,directory,target):
    baseline=preflight(link,enc)
    if any(float(baseline[i])<cap for i,cap in ((6,50),(12,60))):
        raise RuntimeError("Saved PWM limit below trial START cap")

    def status():
        row=link.query("RAM_PI_TRACE",timeout=.15)
        if len(row)!=12 or row[2]!="META" or row[11] not in ("3","4"):
            raise RuntimeError("Firmware must support RAM_PI_TRACE v3 or v4")
        return row

    status() # Capability probe before arming or creating CSV.
    path,output=output_file(directory,f"both_pi_ram_{round(target*100):02d}")
    reason=""
    rows=[]
    meta=None
    owns_trial=False
    with output:
        writer=csv.DictWriter(output,fieldnames=("control_ms","target_mps","side",*RAM_PI_FIELDS,
                                                  "fault","trial_state","trial_stop_ack",
                                                  "stop_command","driver_ack","mechanical_stop"))
        writer.writeheader()
        try:
            link.send("ESTOP",0,"PI08" if target==.08 else "PI10")
            ready=status()
            if ready[3]!="READY" or float(ready[4])!=target or ready[5]!="0" or ready[10]!="NONE":
                raise RuntimeError("RAM PI opt-in denied: "+",".join(ready))
            owns_trial=True
            began=time.monotonic()
            while time.monotonic()-began<5.7:
                if time.monotonic()-began<4.75:link.send("VEL",target,target)
                time.sleep(.05)
                meta=status()
                encoder_ready(enc)
                if meta[3]=="DONE":break
                if meta[3] not in ("READY","ACTIVE"):raise RuntimeError("RAM PI ended: "+",".join(meta))
            else:raise TimeoutError("RAM PI completion timeout")
            if meta[9:11]!=["1","NONE"]:raise RuntimeError("Trial driver STOP not confirmed")
            if verify_stop(link)[11]!="NONE":raise RuntimeError("RAM PI STOP fault")
            if link.query("PID",timeout=.3)[2:]!=baseline[2:]:raise RuntimeError("PID settings changed")
        except (Exception,KeyboardInterrupt) as exc:
            reason=str(exc) or type(exc).__name__
            cleanup_preserving(link,exc)

        try:
            if not owns_trial:raise RuntimeError("RAM PI session never armed")
            meta=status()
            run,total,count,stop_ms=map(int,meta[5:9])
            with_limits=meta[11]=="4"
            if float(meta[4])!=target or not run or not count or count!=min(total,128):
                raise RuntimeError("Incomplete RAM PI trace")
            for i in range(count):
                seq=link.send("GET","RAM_PI_TRACE",i)
                frame=link.wait_reply("RAM_PI_TRACE",seq,timeout=.3)
                if len(frame)!=(39 if with_limits else 35) or frame[2:5]!=["ROW",str(run),str(total-count+i)] or float(frame[6])!=target:
                    raise RuntimeError("Malformed or changed RAM PI trace row")
                for side,offset in (("left",7),("right",21)):
                    data=[fn(v) for fn,v in zip((float,float,float,int,int,float,float,float,int,str),frame[offset:offset+10])]
                    if not all(math.isfinite(v) for v in data if isinstance(v,float)):
                        raise RuntimeError("Non-finite RAM PI trace values")
                    alert=int(frame[offset+10])
                    if not 0<=alert<=3:raise RuntimeError("Invalid RAM PI raw alert")
                    data.extend((("NONE","WARN","LIMIT","INVALID")[alert],int(frame[offset+11])))
                    data.extend((frame[offset+12],int(frame[offset+13])))
                    if with_limits:
                        begin,cap=(35,50) if side=="left" else (37,60)
                        lo,hi=map(int,frame[begin:begin+2])
                        if not 0<=lo<=hi<=10*cap:raise RuntimeError("Invalid RAM PI PWM limits")
                        data.extend((lo/10,hi/10))
                    rows.append(dict(zip(RAM_PI_FIELDS,data),control_ms=int(frame[5]),target_mps=target,side=side))
            if total!=count or status()[2:]!=meta[2:]:raise RuntimeError("RAM PI trace truncated or changed")
        except (Exception,KeyboardInterrupt) as exc:
            reason=reason or str(exc) or type(exc).__name__
            stop_ms=0
        stop=getattr(link,"stop_result",{})
        fault=meta[10] if meta and meta[10]!="NONE" else reason or "NONE"
        evidence=dict(fault=fault,trial_state=meta[3] if meta else "UNKNOWN",trial_stop_ack=int(bool(meta and meta[9]=="1")),
                      stop_command=int(stop.get("command",False)),
                      driver_ack=int(stop.get("driver_ack",False)),mechanical_stop=int(stop.get("mechanical",False)))
        writer.writerows(dict(r,**evidence) for r in rows or [dict(target_mps=target)])
    report=ram_pi_metrics(rows,stop_ms,target)
    safe=(not reason and meta[3]=="DONE" and evidence["fault"]=="NONE" and all(evidence[k] for k in
          ("trial_stop_ack","stop_command","driver_ack","mechanical_stop")) and rows and
          all(r["i2c_error"]==0 and r["stage"]!="UNSAMPLED" and r["raw_alert"] not in ("LIMIT","INVALID") for r in rows))
    tracking=min((r["tracking_result"] for r in report.values()),key=("FAIL","INCONCLUSIVE","PASS").index)
    if not safe and tracking=="PASS":tracking="INCONCLUSIVE"
    startup=min((r["startup_quality"] for r in report.values()),key=("POOR","WARN","GOOD").index)
    left,right=(report[side].get("tail_mean_mps") for side in ("left","right"))
    wheel_delta=abs(left-right) if left is not None and right is not None else None
    passed=safe and tracking=="PASS"
    print(json.dumps(dict(result="PASS" if passed else "FAIL",safety_result="PASS" if safe else "FAIL",
                          tracking_result=tracking,startup_quality=startup,tail_wheel_delta_mps=wheel_delta,
                          reason=reason,csv=str(path),stop=evidence,wheels=report)))
    return 0 if passed else 1


GROUND_FIELDS=("esp_ms","state","estop","left_ticks","right_ticks","left_raw","right_raw",
               "left_filtered","right_filtered","left_pwm_ack","right_pwm_ack","left_i2c","right_i2c",
               "odometry_m","speed_delta_mps")
GROUND_PULSE_FIELDS=("vin_esp_ms","vin_mv","vin_i2c","left_drive_timer_ms","right_drive_timer_ms")
GROUND_PI_FIELDS=tuple(f"{side}_{field}" for side in ("left","right") for field in
                       ("pi_pwm","requested_pwm","no_progress_ms","increase_blocked","at_cap","sustain","stall"))
GROUND_SENT_FIELDS=("left_pwm_sent","right_pwm_sent")
GROUND_STOP_FIELDS=("left_stop_reason","right_stop_reason","left_stop_i2c","right_stop_i2c",
                    "last_vin_esp_ms","last_vin_mv","last_vin_i2c")
GROUND_TARGET=.05
GROUND_TARGET_LOCKED="Ground targets 0.10 and 0.15 m/s are locked pending measured motor current and stopping distance"
GROUND_BREAKAWAY_REQUIRED="ground-test requires an explicitly reviewed --breakaway-pwm (1..60) and --breakaway-reviewed"
LOADED_FIELDS=("capture_id","loaded_side","hold_pwm","elapsed_ms","timer_covered","current_a",
               "current_status","electrical_safety")
LOADED_START_CEILING=120
LOADED_CAPS_VERSION=6
LOADED_STOP_FIELDS=tuple(f"stop_{channel}_{field}" for channel in ("a","b") for field in
                         ("sent_ms","sent_left_ticks","sent_right_ticks","returned_ms",
                          "returned_left_ticks","returned_right_ticks","i2c"))


def encoder_capture_meta(link):
    frame=link.query("ENC_CAPTURE",timeout=.3)
    if len(frame)!=21 or frame[2:4]!=["META","1"]:
        raise RuntimeError("Expected ENC_CAPTURE protocol v1")
    return frame


def encoder_edge_totals(link):
    frame=link.query("ENC_EDGE_COUNTS",timeout=.3)
    if len(frame)!=14 or frame[2]!="1":
        raise RuntimeError("Expected ENC_EDGE_COUNTS protocol v1")
    return frame


def run_encoder_capture(link, side, duration_ms, edge_mode=None):
    tel=telemetry(link.query("TEL",timeout=.3))
    if tel[10]!="1" or any(float(tel[i])!=0 for i in (2,3,6,7)):
        raise RuntimeError("Capture requires E-stop ON and both motors STOPPED")

    if encoder_capture_meta(link)[5]=="ACTIVE":raise RuntimeError("Another encoder capture is active")
    if edge_mode is not None:
        encoder_edge_totals(link)
    print(f"Capturing {side.upper()} for {duration_ms} ms. Turn the wheel slowly by hand.",file=sys.stderr,flush=True)
    wheel="R" if side=="right" else "L"
    if edge_mode is None:
        run=link.send("ENC_CAPTURE","START",wheel,duration_ms)
    else:
        run=link.send("ENC_CAPTURE","COUNT",wheel,duration_ms,edge_mode)
    if link.wait_reply("ENC_CAPTURE",run,timeout=.4)[2:]!=["ACK"]:
        raise RuntimeError("Encoder capture was not acknowledged")
    deadline=time.monotonic()+duration_ms/1000+1
    while time.monotonic()<deadline:
        snapshot=encoder_capture_meta(link)
        if snapshot[4]!=run or snapshot[6:8]!=[wheel,str(duration_ms)]:
            raise RuntimeError("Encoder capture identity changed")
        if snapshot[5]!="ACTIVE":break
        time.sleep(.05)
    else:raise TimeoutError("Encoder capture did not finish")
    return run,snapshot


def encoder_edge_session(link, duration_ms, edge, directory):
    is_json = Path(directory).suffix.lower() == ".json"
    path, output = output_file(directory, "encoder_edges_right", ext=".json" if is_json else ".csv")
    with output:
        mode={"both":"BOTH","rising":"RISE","falling":"FALL"}[edge]
        run,snapshot=run_encoder_capture(link,"right",duration_ms,mode)
        frame=encoder_edge_totals(link)
        if frame[3:5]!=[run,mode] or encoder_capture_meta(link)[2:]!=snapshot[2:]:
            raise RuntimeError("Encoder edge count changed during download")
        state=snapshot[5]
        elapsed,hz,ab,end_ab,count,dropped,isr_begin,isr_end,pcnt_begin,pcnt_end,err_begin,err_end,driver_error=map(int,snapshot[8:])
        irq_a,irq_b,valid,invalid,same,edge_a,edge_b,err_a,err_b=map(int,frame[5:])
        if state not in ("DONE","ABORTED","ERROR") or hz or count or dropped or not (0<=ab<=3 and 0<=end_ab<=3):
            raise RuntimeError("Malformed encoder edge summary")
        report=dict(side="right",edge=edge,state=state,elapsed_us=elapsed,gpio4_edges=None if err_a else edge_a,
                    gpio5_edges=None if err_b else edge_b,gpio4_error=err_a,gpio5_error=err_b,irq_a=irq_a,irq_b=irq_b,
                    valid=valid,invalid=invalid,same=same,isr_delta=signed_delta(isr_end,isr_begin),
                    quadrature_delta=None if err_begin or err_end else signed_delta(pcnt_end,pcnt_begin),
                    pcnt_start_error=err_begin,pcnt_end_error=err_end,driver_error=driver_error,
                    irq_minus_gpio4_edges=irq_a-edge_a if edge=="both" and not err_a else None,
                    irq_minus_gpio5_edges=irq_b-edge_b if edge=="both" and not err_b else None,
                    start_ab=f"{ab:02b}",end_ab=f"{end_ab:02b}")
        if is_json:
            output.write(json.dumps(report, indent=2) + "\n")
        else:
            writer = csv.DictWriter(output, fieldnames=tuple(report))
            writer.writeheader()
            writer.writerow(report)
    summary = dict(report, output=str(path), **({"json": str(path)} if is_json else {"csv": str(path)}))
    print(json.dumps(summary, indent=2))
    return int(state != "DONE" or bool(err_a or err_b or err_begin or err_end or driver_error))


def encoder_capture_session(link, side, duration_ms, directory):
    is_json = Path(directory).suffix.lower() == ".json"
    path, output = output_file(directory, f"encoder_capture_{side}", ext=".json" if is_json else ".csv")
    with output:
        run, snapshot = run_encoder_capture(link, side, duration_ms)
        state = snapshot[5]
        elapsed, hz, ab, end_ab, count, dropped, isr_begin, isr_end, pcnt_begin, pcnt_end, err_begin, err_end, driver_error = map(int, snapshot[8:])
        if state not in ("DONE", "OVERFLOW", "ABORTED", "ERROR") or not (0 <= count <= 1024 and hz > 0 and 0 <= ab <= 3 and 0 <= end_ab <= 3):
            raise RuntimeError("Malformed encoder capture summary")
        events = []
        for index in range(0, count, 8):
            seq = link.send("GET", "ENC_CAPTURE", index)
            row = link.wait_reply("ENC_CAPTURE", seq, timeout=.3)
            if row[2:5] != ["ROW", run, str(index)] or len(row) != 5 + 3 * min(count - index, 8):
                raise RuntimeError("Incomplete encoder capture block")
            for i in range(5, len(row), 3):
                ts, channel, level = map(int, row[i:i+3])
                if not 0 <= ts < 2**32 or channel not in (0, 1) or level not in (0, 1):
                    raise RuntimeError("Invalid encoder capture event")
                events.append((ts, channel, level))
        if encoder_capture_meta(link)[2:] != snapshot[2:]:
            raise RuntimeError("Encoder capture changed during download")

        # Sort in the common, wrapping hardware clock, not in callback delivery order.
        reference = events[0][0] if events else 0
        events.sort(key=lambda event: signed_delta(event[0], reference))
        first = events[0][0] if events else 0
        positive = (2, 0, 3, 1)
        captured_ticks = repeat_edges = two_bit = 0
        rows = []
        for ts, group in groupby(events, lambda event: event[0]):
            previous = ab
            edges = []
            for _, channel, level in group:
                mask = 2 >> channel
                if bool(ab & mask) == bool(level): repeat_edges += 1
                ab = (ab & ~mask) | (mask if level else 0)
                edges.append("AB"[channel] + ("+" if level else "-"))
            transition = "same" if previous == ab else "two-bit" if previous ^ ab == 3 else "valid"
            two_bit += transition == "two-bit"
            if transition == "valid": captured_ticks += 1 if positive[previous] == ab else -1
            rows.append(dict(timestamp_ticks=ts, relative_us=f"{signed_delta(ts,first)*1e6/hz:.3f}", edges=" ".join(edges),
                             ab_before=f"{previous:02b}", ab_after=f"{ab:02b}", transition=transition, same_timestamp=int(len(edges) > 1)))
        gaps = [signed_delta(b[0], a[0]) * 1e6 / hz for a, b in zip(events, events[1:]) if a[1] != b[1]]
        evidence = dict(side=side, state=state, clock_hz=hz, elapsed_us=elapsed, events=count, buffer_overflow=int(dropped > 0),
                        software_dropped=dropped, hardware_lost_edges="UNKNOWN", repeated_polarity=repeat_edges,
                        two_bit_transitions=two_bit, min_ab_edge_gap_us=min(gaps) if gaps else None,
                        reconstructed_ticks=captured_ticks, isr_delta=signed_delta(isr_end, isr_begin),
                        pcnt_delta=None if err_begin or err_end else signed_delta(pcnt_end, pcnt_begin),
                        pcnt_start_error=err_begin, pcnt_end_error=err_end, driver_error=driver_error,
                        start_ab=f"{int(snapshot[10]):02b}", end_gpio_ab=f"{end_ab:02b}", end_matches=int(ab == end_ab))
        if is_json:
            output.write(json.dumps(dict(evidence=evidence, events=rows), indent=2) + "\n")
        else:
            writer = csv.DictWriter(output, fieldnames=("timestamp_ticks", "relative_us", "edges", "ab_before", "ab_after",
                                                        "transition", "same_timestamp", *evidence))
            writer.writeheader()
            writer.writerows(dict(row, **evidence) for row in rows or [{}])
    summary = dict(evidence, output=str(path), **({"json": str(path)} if is_json else {"csv": str(path)}))
    print(json.dumps(summary, indent=2))
    return 0 if state == "DONE" else 1


def motor_diag_session(link, direction, pwm, duration_ms, channel, directory):
    tel = telemetry(link.query("TEL", timeout=0.3))
    if tel[10] != "1" or any(float(tel[i]) != 0 for i in (2, 3, 6, 7)):
        raise RuntimeError("Robot not stopped with E-stop ON")
    fw = link.query("FW", timeout=0.3)
    if len(fw) < 5 or fw[2] != "V2_1_BENCH" or "MOTOR_DIAG" not in fw[5:]:
        raise RuntimeError("Firmware does not advertise MOTOR_DIAG")
    fresh_vin(link)

    # Safely pre-reserve log file BEFORE USB TAKE and before any motor run command
    is_json = Path(directory).suffix.lower() == ".json"
    path, output = output_file(directory, f"motor_diag_{channel.lower()}_{direction.lower()}", ext=".json" if is_json else ".csv")

    acquired = False
    written = False
    rows = []
    final_status = None
    try:
        link.usb_take(timeout=0.4)
        acquired = True
        dir_upper = direction.upper()
        seq = link.send("MOTOR_DIAG", channel, dir_upper, pwm, duration_ms)
        ack = link.wait_reply("USB", seq, timeout=0.5)
        if len(ack) < 3 or ack[2] != "MOTOR_DIAG_ACCEPTED":
            raise RuntimeError(f"MOTOR_DIAG rejected: {','.join(ack[2:])}")

        deadline = time.monotonic() + (duration_ms / 1000.0) + 2.0
        while time.monotonic() < deadline:
            time.sleep(0.1)
            status = link.query("MOTOR_DIAG", timeout=0.4)
            if len(status) >= 15:
                final_status = status
                rows.append(dict(
                    seq=status[1], state=status[2], channel=status[3], direction=status[4],
                    pwm=status[5], requested_ms=status[6], elapsed_ms=status[7],
                    ticks=status[8], avg_speed=status[9], vin=status[10],
                    driver_err=status[11], stop_ack=status[12], estop=status[13], fault=status[14]
                ))
                if status[2] in ("DONE", "FAULT", "ABORTED"):
                    break
        if final_status is None or final_status[2] not in ("DONE", "FAULT", "ABORTED"):
            raise TimeoutError("MOTOR_DIAG did not finish within timeout")

        if is_json:
            output.write(json.dumps(dict(
                command="motor-diag", channel=channel, direction=direction, pwm=pwm, duration_ms=duration_ms,
                state=final_status[2], ticks=int(final_status[8]), avg_speed=float(final_status[9]),
                vin=float(final_status[10]), driver_err=int(final_status[11]),
                stop_ack=final_status[12], estop=int(final_status[13]), fault=final_status[14],
                rows=rows
            ), indent=2) + "\n")
        else:
            fieldnames = ("seq", "state", "channel", "direction", "pwm", "requested_ms", "elapsed_ms",
                          "ticks", "avg_speed", "vin", "driver_err", "stop_ack", "estop", "fault")
            writer = csv.DictWriter(output, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        output.flush()
        written = True
    except Exception as err:
        if not written and output and not output.closed:
            try:
                if is_json:
                    output.write(json.dumps(dict(
                        command="motor-diag", channel=channel, direction=direction, pwm=pwm, duration_ms=duration_ms,
                        state=final_status[2] if final_status else "ERROR",
                        error=str(err), rows=rows
                    ), indent=2) + "\n")
                else:
                    fieldnames = ("seq", "state", "channel", "direction", "pwm", "requested_ms", "elapsed_ms",
                                  "ticks", "avg_speed", "vin", "driver_err", "stop_ack", "estop", "fault", "error")
                    writer = csv.DictWriter(output, fieldnames=fieldnames)
                    writer.writeheader()
                    if rows:
                        for r in rows:
                            writer.writerow(dict(r, error=str(err)))
                    else:
                        writer.writerow(dict(state="ERROR", channel=channel, direction=direction, pwm=pwm,
                                             requested_ms=duration_ms, error=str(err)))
                output.flush()
                written = True
            except Exception:
                pass
        raise
    finally:
        if output and not output.closed:
            output.close()
        if acquired:
            verify_usb_stop(link, timeout=1.0)
            link.usb_release(timeout=1.0)
            acquired = False

    summary = dict(
        command="motor-diag", channel=channel, direction=direction, pwm=pwm, duration_ms=duration_ms,
        state=final_status[2], ticks=int(final_status[8]), avg_speed=float(final_status[9]),
        vin=float(final_status[10]), driver_err=int(final_status[11]),
        stop_ack=final_status[12], estop=int(final_status[13]), fault=final_status[14],
        cleanup="STOP_VERIFIED_AND_RELEASED",
        samples=len(rows), output=str(path),
        **({"json": str(path)} if is_json else {"csv": str(path)})
    )
    print(json.dumps(summary, indent=2))
    return 0 if (final_status[2] == "DONE" and final_status[12] == "STOP_ACK" and
                 final_status[13] == "1" and final_status[14] == "NONE") else 1


def pid_test_session(link, side, target, directory):
    tel = telemetry(link.query("TEL", timeout=0.3))
    if tel[10] != "1" or any(float(tel[i]) != 0 for i in (2, 3, 6, 7)):
        raise RuntimeError("Robot not stopped with E-stop ON")
    fw = link.query("FW", timeout=0.3)
    if len(fw) < 5 or fw[2] != "V2_1_BENCH" or "PID_TEST" not in fw[5:]:
        raise RuntimeError("Firmware does not advertise PID_TEST")
    fresh_vin(link)

    # Safely pre-reserve log file BEFORE USB TAKE and before any motor run command
    is_json = Path(directory).suffix.lower() == ".json"
    path, output = output_file(directory, f"pid_test_{side.lower()}", ext=".json" if is_json else ".csv")

    acquired = False
    written = False
    trace_rows = []
    final_status = None
    try:
        link.usb_take(timeout=0.4)
        acquired = True
        side_upper = side.upper()
        seq = link.send("PID_TEST", side_upper, f"{target:.6f}")
        ack = link.wait_reply("USB", seq, timeout=0.5)
        if len(ack) < 3 or ack[2] != "PID_TEST_ACCEPTED":
            raise RuntimeError(f"PID_TEST rejected: {','.join(ack[2:])}")

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            time.sleep(0.1)
            status = link.query("PID_TEST", timeout=0.4)
            trace = link.query("PID_TRACE", timeout=0.4)
            if len(status) >= 17:
                final_status = status
            if len(trace) >= 24:
                trace_rows.append(dict(
                    seq=trace[1], side=trace[2], isr_left=trace[3], isr_right=trace[4],
                    raw_total=trace[5], raw_delta=trace[6], enc_delta=trace[7], pid_delta=trace[8],
                    raw_mps=trace[9], enc_mps=trace[10], pid_mps=trace[11], filtered=trace[12],
                    pid_pwm=trace[13], sent_a=trace[14], sent_b=trace[15],
                    enc_sign=trace[16], pid_sign=trace[17], motor_sign=trace[18],
                    dt_ms=trace[19], reference=trace[20], coast=trace[21],
                    i2c_a=trace[22], i2c_b=trace[23]
                ))
            if final_status and final_status[2] in ("DONE", "FAULT", "ABORTED"):
                break
        if final_status is None or final_status[2] not in ("DONE", "FAULT", "ABORTED"):
            raise TimeoutError("PID_TEST did not finish within timeout")

        if is_json:
            output.write(json.dumps(dict(
                command="pid-test", side=side, target_mps=target,
                state=final_status[2], last_pwm=int(final_status[7]), ticks=int(final_status[9]),
                elapsed_ms=int(final_status[10]), duration_ms=int(final_status[11]),
                vin=float(final_status[12]), i2c_error=int(final_status[13]),
                stop_ack=final_status[14], estop=int(final_status[15]), fault=final_status[16],
                trace=trace_rows
            ), indent=2) + "\n")
        else:
            fieldnames = ("seq", "side", "isr_left", "isr_right", "raw_total", "raw_delta",
                          "enc_delta", "pid_delta", "raw_mps", "enc_mps", "pid_mps", "filtered",
                          "pid_pwm", "sent_a", "sent_b", "enc_sign", "pid_sign", "motor_sign",
                          "dt_ms", "reference", "coast", "i2c_a", "i2c_b")
            writer = csv.DictWriter(output, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(trace_rows)
        output.flush()
        written = True
    except Exception as err:
        if not written and output and not output.closed:
            try:
                if is_json:
                    output.write(json.dumps(dict(
                        command="pid-test", side=side, target_mps=target,
                        state=final_status[2] if final_status else "ERROR",
                        error=str(err), trace=trace_rows
                    ), indent=2) + "\n")
                else:
                    fieldnames = ("seq", "side", "isr_left", "isr_right", "raw_total", "raw_delta",
                                  "enc_delta", "pid_delta", "raw_mps", "enc_mps", "pid_mps", "filtered",
                                  "pid_pwm", "sent_a", "sent_b", "enc_sign", "pid_sign", "motor_sign",
                                  "dt_ms", "reference", "coast", "i2c_a", "i2c_b", "error")
                    writer = csv.DictWriter(output, fieldnames=fieldnames)
                    writer.writeheader()
                    if trace_rows:
                        for r in trace_rows:
                            writer.writerow(dict(r, error=str(err)))
                    else:
                        writer.writerow(dict(state="ERROR", side=side, target_mps=target, error=str(err)))
                output.flush()
                written = True
            except Exception:
                pass
        raise
    finally:
        if output and not output.closed:
            output.close()
        if acquired:
            verify_usb_stop(link, timeout=1.0)
            link.usb_release(timeout=1.0)
            acquired = False

    summary = dict(
        command="pid-test", side=side, target_mps=target,
        state=final_status[2], last_pwm=int(final_status[7]), ticks=int(final_status[9]),
        elapsed_ms=int(final_status[10]), duration_ms=int(final_status[11]),
        vin=float(final_status[12]), i2c_error=int(final_status[13]),
        stop_ack=final_status[14], estop=int(final_status[15]), fault=final_status[16],
        cleanup="STOP_VERIFIED_AND_RELEASED",
        samples=len(trace_rows), output=str(path),
        **({"json": str(path)} if is_json else {"csv": str(path)})
    )
    print(json.dumps(summary, indent=2))
    return 0 if (final_status[2] == "DONE" and final_status[14] == "STOP_ACK" and
                 final_status[15] == "1" and final_status[16] == "NONE") else 1


def cfg_session(link, key=None, value=None, *, read_only=False):
    tel = telemetry(link.query("TEL", timeout=0.3))
    if tel[10] != "1" or any(float(tel[i]) != 0 for i in (2, 3, 6, 7)):
        raise RuntimeError("Configure parameters only when stopped with E-stop ON")
    if read_only or key is None:
        pid = link.query("PID", timeout=0.3)
        stat = link.query("STAT", timeout=0.3)
        if len(pid) < 16 or pid[0] != "PID":
            raise RuntimeError(f"Malformed PID response: {','.join(pid)}")
        if len(stat) < 19 or stat[0] != "STAT":
            raise RuntimeError(f"Malformed STAT response: {','.join(stat)}")
        result = dict(
            mode="read",
            active_ram_control=dict(
                left_wheel=dict(kp=float(pid[2]), ki=float(pid[3]), kd=float(pid[4]),
                                min_pwm=float(pid[5]), max_pwm=float(pid[6]), kv=float(pid[7])),
                right_wheel=dict(kp=float(pid[8]), ki=float(pid[9]), kd=float(pid[10]),
                                 min_pwm=float(pid[11]), max_pwm=float(pid[12]), kv=float(pid[13])),
                filter_ms=float(pid[14]),
                slew=float(pid[15])
            ),
            runtime_hardware_config=dict(
                cpr=float(stat[2]),
                wheel_diameter_m=float(stat[3]),
                wheel_track_m=float(stat[4]),
                motor_signs=dict(motor_a=int(stat[5]), motor_b=int(stat[6])),
                encoder_signs=dict(left=int(stat[7]), right=int(stat[8])),
                pid_signs=dict(left=int(stat[9]), right=int(stat[10]))
            ),
            system_status=dict(
                imu_ok=bool(int(stat[16])),
                estop=bool(int(stat[17])),
                fault=stat[18]
            ),
            nvs_info="NVS stores pid_v2 (ControlSettings v2) and persistent signs (mas, els, ers, p_ls, p_rs)"
        )
        print(json.dumps(result, indent=2))
        return 0
    if key not in SUPPORTED_CFG_KEYS:
        raise ValueError(f"Unsupported CFG key '{key}'; must be one of {SUPPORTED_CFG_KEYS}")
    seq = link.send("CFG", key, value)
    ack = link.wait_reply("ACK", seq, timeout=0.5)
    if len(ack) < 4 or ack[3] != "OK":
        raise RuntimeError(f"CFG rejected: {','.join(ack[2:])}")
    pid_row = link.query("PID", timeout=0.3)
    stat_row = link.query("STAT", timeout=0.3)
    result = dict(
        key=key, value=value, status=ack[3],
        updated_ram_pid=pid_row[2:] if len(pid_row) >= 16 else pid_row,
        runtime_stat=stat_row[2:] if len(stat_row) >= 19 else stat_row
    )
    print(json.dumps(result, indent=2))
    return 0


def ground_motion_enabled(link):
    try:
        frame=link.query("GROUND_SAFETY",timeout=.15)
        return len(frame)==5 and frame[2]=="1" and frame[3]=="ENABLED"
    except (OSError,RuntimeError):
        return False


def ground_test_session(link,enc,directory,pulse_pwm=None,loaded_side=None,hold_pwm=0,*,
                        target=GROUND_TARGET,approved_start_pwm=None):
    loaded=loaded_side is not None
    if not loaded and target!=GROUND_TARGET:
        raise RuntimeError(GROUND_TARGET_LOCKED)
    if not loaded and (pulse_pwm is None or not 1<=pulse_pwm<=60):
        raise RuntimeError(GROUND_BREAKAWAY_REQUIRED)
    if loaded and (loaded_side not in ("left","right") or hold_pwm or not 1 <= (pulse_pwm or 0) <= LOADED_START_CEILING
                   or approved_start_pwm!=pulse_pwm):
        print(json.dumps(dict(result="BLOCKED_SAFETY",safety_result="BLOCKED_SAFETY",reason=
                              "Requires explicit approval for the selected wheel's START PWM and HOLD=0")))
        return 3
    if not loaded and not ground_motion_enabled(link):
        print(json.dumps(dict(result="BLOCKED_SAFETY",safety_result="BLOCKED_SAFETY",reason=
                              "Ground Test requires separate safety approval")))
        return 3
    selector="LOADED" if loaded else "GROUND"
    def status():
        frame=link.query(selector,timeout=.15)
        if loaded:
            if len(frame)!=18 or frame[2]!="META" or frame[13]!="3":
                raise RuntimeError("Expected LOADED characterization firmware")
        elif len(frame)!=21 or frame[2]!="META" or frame[13]!="7":
            raise RuntimeError("GROUND_TEST requires trace v7 with START60 handoff diagnostics")
        return frame

    moving_states=("READY","BREAKAWAY","ACTIVE","HOLD")
    if status()[4] in (*moving_states,"VERIFY_STOP"):
        raise RuntimeError("Another GROUND_TEST session owns UART")
    if loaded:
        message=f"LOADED characterization requires firmware with LOADED_CAPS v{LOADED_CAPS_VERSION}"
        try:
            capabilities=link.query("LOADED_CAPS",timeout=.15)
        except (Rejected,TimeoutError) as exc:
            raise RuntimeError(message) from exc
        if (len(capabilities)!=7 or capabilities[2:5]!=[str(LOADED_CAPS_VERSION),str(LOADED_START_CEILING),"0"] or
                not capabilities[5].isdigit() or int(capabilities[5])>0xffffffff or capabilities[6] not in ("0","1")):
            raise RuntimeError(message)
        if capabilities[6]=="1":
            print(json.dumps(dict(result="BLOCKED_SAFETY",safety_result="BLOCKED_SAFETY",
                                  reason="A loaded START was already attempted in this boot")))
            return 3
        approved_boot=capabilities[5]
    pid=preflight(link,enc)
    if loaded:
        saved_cap=float(pid[6 if loaded_side=="left" else 12])
        if pulse_pwm>saved_cap:
            raise RuntimeError(f"{loaded_side.upper()} saved MAXPWM={saved_cap:g}; requested START={pulse_pwm}, HOLD=0")
    rows=[]
    loaded_stop={}
    reason=""
    run=None
    meta=None
    trace_complete=False
    path,output=output_file(directory,f"loaded_{loaded_side}" if loaded else "ground_test")
    with output:
        writer=csv.DictWriter(output,fieldnames=("target_mps",*GROUND_FIELDS,*GROUND_PULSE_FIELDS,*GROUND_PI_FIELDS,
                                                  *((*LOADED_FIELDS,*LOADED_STOP_FIELDS,"left_ticks_after_stop_a_ack",
                                                     "right_ticks_after_stop_b_ack") if loaded
                                                    else (*GROUND_SENT_FIELDS,*GROUND_STOP_FIELDS,
                                                                                "safety_result","tracking_result")),
                                                  "breakaway_pwm","baseline_vin_mv","result_state","fault",
                                                  "stop_esp_ms","stop_sent","driver_ack","encoder_stop",
                                                  "host_driver_ack","host_encoder_stop","host_error"))
        writer.writeheader()
        try:
            if loaded:
                side="L" if loaded_side=="left" else "R"
                run=link.send("GROUND_TEST","START","CLEAR","FIXTURE","CUTOFF","LOADED",side,pulse_pwm,hold_pwm,
                              f"APPROVED_{loaded_side.upper()}",approved_start_pwm,approved_boot)
            else:
                run=link.send("GROUND_TEST","START","CLEAR","FLOOR","CUTOFF","TARGET",round(target*1000),
                              "BREAKAWAY",pulse_pwm,"REVIEWED")
            deadline=time.monotonic()+6
            while time.monotonic()<deadline:
                meta=status()
                if meta[3]!=run:raise RuntimeError("GROUND_TEST START was not accepted")
                if pulse_pwm is not None and int(meta[14])!=pulse_pwm:
                    raise RuntimeError("GROUND_TEST breakaway PWM mismatch")
                if loaded and (meta[16:]!=[side,"0"] or meta[4]=="HOLD"):
                    raise RuntimeError("LOADED side or HOLD mismatch")
                if meta[4]=="DONE":break
                if meta[4] not in (*moving_states,"VERIFY_STOP"):
                    raise RuntimeError("GROUND_TEST ended: "+",".join(meta))
                encoder_ready(enc)
                if meta[4] in moving_states:
                    link.send("GROUND_TEST","HB",run)
                time.sleep(.05)
            else:raise TimeoutError("GROUND_TEST timed out")
        except (Exception,KeyboardInterrupt) as exc:
            reason=str(exc) or type(exc).__name__
        try:
            verify_stop(link)
        except (Exception,KeyboardInterrupt) as exc:
            reason=reason or str(exc) or type(exc).__name__
        try:
            meta=status()
            if run is None or meta[3]!=run or meta[4] in (*moving_states,"VERIFY_STOP"):
                raise RuntimeError("GROUND_TEST trace unavailable")
            count=int(meta[5])
            if not 0<=count<=108:raise RuntimeError("Invalid GROUND_TEST trace count")
            fields=(*GROUND_FIELDS,*GROUND_PULSE_FIELDS)
            trace_pwm_limit=LOADED_START_CEILING if loaded else 60
            for i in range(count):
                seq=link.send("GET",selector,i)
                frame=link.wait_reply(selector,seq,timeout=.2)
                end=len(fields)+5
                if len(frame)!=end+8+int(loaded) or frame[2:5]!=["ROW",run,str(i)]:
                    raise RuntimeError("Invalid GROUND_TEST trace row")
                row=dict(zip(fields,frame[5:end]))
                for key in ("left_ticks","right_ticks"):
                    row[key]=int(row[key])
                for j,side in enumerate(("left","right")):
                    pi,requested,age,flags=map(int,frame[end+4*j:end+4*(j+1)])
                    if not 0<=flags<=15 or not 0<=requested<=trace_pwm_limit or not 0<=age<=4000:
                        raise RuntimeError("Invalid GROUND_TEST PI diagnostics")
                    row.update({f"{side}_{field}":value for field,value in zip(
                        ("pi_pwm","requested_pwm","no_progress_ms","increase_blocked","at_cap","sustain","stall"),
                        ("" if pi==-32768 else pi/10,requested,age,*(int(bool(flags&bit)) for bit in (1,2,4,8))))})
                    if not loaded:
                        # Firmware checks both saved caps and the fixed A+/B- mapping before START.
                        row[f"{side}_pwm_sent"]=(requested if j==0 else -requested) if row[f"{side}_i2c"]!="-1" else ""
                if loaded:
                    if frame[-1] not in ("0","1"):raise RuntimeError("Invalid LOADED timer coverage")
                    row.update(target_mps="",elapsed_ms=(int(row["esp_ms"])-int(meta[6]))%2**32,
                               timer_covered=frame[-1])
                if not all(math.isfinite(float(row[k])) for k in
                           ("left_raw","right_raw","left_filtered","right_filtered","odometry_m","speed_delta_mps")):
                    raise RuntimeError("Non-finite GROUND_TEST trace")
                rows.append(row)
            if status()[2:]!=meta[2:]:raise RuntimeError("GROUND_TEST trace changed")
            if loaded:
                frame=link.query("LOADED_STOP",timeout=.2)
                if len(frame)==4 and frame[2:]==[run,"0"]:
                    if meta[4]=="DONE":raise RuntimeError("LOADED STOP snapshots unavailable")
                elif len(frame)==4+len(LOADED_STOP_FIELDS) and frame[2:4]==[run,"1"]:
                    loaded_stop=dict(zip(LOADED_STOP_FIELDS,map(int,frame[4:])))
                    channel="a" if loaded_side=="left" else "b"
                    stop=f"stop_{channel}"
                    ticks=f"{loaded_side}_ticks"
                    for r in rows:
                        if (r["state"]=="VERIFY_STOP" and loaded_stop[f"{stop}_i2c"]==0 and
                            (int(r["esp_ms"])-loaded_stop[f"{stop}_returned_ms"])%2**32<2**31):
                            r[f"{ticks}_after_stop_{channel}_ack"]=r[ticks]-loaded_stop[f"{stop}_returned_{ticks}"]
                else:raise RuntimeError("Invalid LOADED STOP snapshots")
            trace_complete=True
        except (Exception,KeyboardInterrupt) as exc:
            reason=reason or str(exc) or type(exc).__name__
        stop=getattr(link,"stop_result",{})
        evidence=dict(result_state=meta[4] if meta and meta[3]==run else "UNKNOWN",
                      fault=meta[12] if meta and meta[3]==run else stop.get("fault","UNKNOWN"),
                      breakaway_pwm=meta[14] if meta and len(meta)>=16 and meta[3]==run else pulse_pwm or "",
                      baseline_vin_mv=meta[15] if meta and len(meta)>=16 and meta[3]==run else "",
                      stop_esp_ms=meta[7] if meta and meta[3]==run else "",
                      stop_sent=int(bool(meta and meta[3]==run and meta[9]=="1")),
                      driver_ack=int(bool(meta and meta[3]==run and meta[10]=="1")),
                      encoder_stop=int(bool(meta and meta[3]==run and meta[11]=="1")),
                      host_driver_ack=int(stop.get("driver_ack",False)),host_encoder_stop=int(stop.get("mechanical",False)),
                      host_error=reason)
        if loaded:
            evidence.update(capture_id=path.stem,loaded_side=loaded_side,hold_pwm=hold_pwm,current_a="",
                            current_status="UNMEASURED",electrical_safety="UNVERIFIED")
            evidence.update(loaded_stop)
        else:
            cause=evidence["fault"]
            if cause=="NONE":
                cause={"DONE":"DISTANCE_TARGET","ABORTED":"OPERATOR_STOP_OR_ESTOP"}.get(evidence["result_state"],"UNKNOWN")
            details=meta[16:] if meta and meta[3]==run else [""]*5
            evidence.update(zip(GROUND_STOP_FIELDS,(cause,cause,*details)))

        final=rows[-1] if rows else {}
        final_distance=float(final["odometry_m"]) if final else None
        safe=(not reason and evidence["result_state"]=="DONE" and evidence["fault"]=="NONE" and
              all(evidence[k] for k in ("stop_sent","driver_ack","encoder_stop","host_driver_ack","host_encoder_stop")) and
              final.get("state")=="VERIFY_STOP" and final.get("estop")=="1" and
              bool(stop.get("command")) and meta[8]=="1" and final_distance is not None and
              0<=final_distance<=(.12 if loaded else .10))
        if not loaded:
            if safe:
                max_travel=max(abs(final[side+"_ticks"])*math.pi*.065/cpr for side,cpr in WHEEL_CPR.items())
                safe=.09<=max_travel<=.10 and evidence["left_stop_i2c"]==evidence["right_stop_i2c"]=="0"
            cruise=[r for r in rows if r["state"]=="ACTIVE" and .03<=float(r["odometry_m"])<=.09]
            means={}
            if trace_complete and len(cruise)>=12:
                means={side:statistics.mean(float(r[side+"_filtered"]) for r in cruise) for side in ("left","right")}
            tracking_result="NOT_EVALUATED"
            if means:
                tracking_result="PASS" if all(round(.9*target,5)<=v<=round(1.1*target,5) for v in means.values()) else "FAIL"
            safety_result="PASS" if safe else "FAIL"
            evidence.update(target_mps=target,safety_result=safety_result,tracking_result=tracking_result)
        writer.writerows(dict(r,**evidence) for r in rows or [{}])

    if loaded:
        other="right" if loaded_side=="left" else "left"
        expected_pwm=pulse_pwm if loaded_side=="left" else -pulse_pwm
        pulse_ack=any(r["state"]=="BREAKAWAY" and int(r[loaded_side+"_pwm_ack"])==expected_pwm and
                      r[loaded_side+"_i2c"]==r[other+"_i2c"]==r[other+"_pwm_ack"]=="0" for r in rows)
        qualified=pulse_ack and any(r["state"]=="QUALIFIED" and r["timer_covered"]=="1" and
                                    int(r[loaded_side+"_ticks"])>=6 for r in rows)
        hold=[r for r in rows if r["state"]=="HOLD" and r["timer_covered"]=="1"]
        speeds=[float(r[loaded_side+"_raw"]) for r in hold]
        # A short, timed HOLD records a candidate; it cannot establish minimum steady PWM.
        result="FAIL" if not safe or not qualified else "INCONCLUSIVE" if hold_pwm else "PASS"
        print(json.dumps(dict(result=result,safety_result="PASS" if safe else "FAIL",qualified=qualified,
                              covered_hold_samples=len(speeds),hold_mean_mps=statistics.mean(speeds) if speeds else None,
                              encoder_wheel_travel_m=final_distance,stop=evidence,csv=str(path))))
        return {"PASS":0,"FAIL":1,"INCONCLUSIVE":2}[result]
    result="PASS" if safe and tracking_result=="PASS" else "INCONCLUSIVE" if safe and tracking_result=="NOT_EVALUATED" else "FAIL"
    print(json.dumps(dict(result=result,target_mps=target,safety_result=safety_result,
                          tracking_result=tracking_result,mean_mps=means,odometry_m=final_distance,stop=evidence,csv=str(path))))
    return {"PASS":0,"FAIL":1,"INCONCLUSIVE":2}[result]


def attach_loaded_current(capture,sensor):
    with capture.open(newline="",encoding="utf-8") as source:
        reader=csv.DictReader(source);fields=reader.fieldnames;rows=list(reader)
    if not rows or not {"capture_id","loaded_side","esp_ms","current_a"}.issubset(fields or ()):
        raise ValueError("Expected a LOADED capture CSV")
    capture_id=rows[0]["capture_id"]
    if not capture_id or any(row["capture_id"]!=capture_id for row in rows):
        raise ValueError("Expected one LOADED capture_id")
    wanted={int(r["esp_ms"]) for r in rows if r["esp_ms"]}
    matched={}
    with sensor.open(newline="",encoding="utf-8") as source:
        for row in csv.DictReader(source):
            if row["capture_id"]!=capture_id:raise ValueError("Current CSV capture_id mismatch")
            stamp=int(row["esp_ms"]);amps=float(row["current_a"])
            if not math.isfinite(amps) or stamp in matched:raise ValueError("Invalid current CSV sample")
            if stamp in wanted:matched[stamp]=amps
    if not matched:raise ValueError("No current samples on the same ESP32 timestamps")
    fields=[*fields,*(field for field in ("current_status","electrical_safety") if field not in fields)]
    path,output=output_file(capture.parent,capture.stem+"_current")
    with output:
        writer=csv.DictWriter(output,fieldnames=fields);writer.writeheader()
        for row in rows:
            row["current_a"]=matched.get(int(row["esp_ms"]),row["current_a"]) if row["esp_ms"] else ""
            row["current_status"]="UNMEASURED" if row["current_a"]=="" else "MEASURED"
            row["electrical_safety"]="UNVERIFIED"
            writer.writerow(row)
    print(path)
    return 0


def normalize_port_argv(argv):
    if "--port" in argv:
        idx = argv.index("--port")
        if idx + 1 < len(argv):
            val = argv[idx + 1]
            rest = argv[:idx] + argv[idx+2:]
            return ["--port", val] + rest
    return argv


FLOOR_PROBE_FIELDS=("esp_ms","state","write_mask",*(f"{side}_{field}" for side in ("left","right") for field in
    ("pwm_requested","pwm_ack","i2c_result","lease_ms","ticks","raw_mps","filtered_mps","distance_m")))
FLOOR_PROBE_V2_FIELDS=("estimate_window_ms","left_estimated_mps","left_pwm_reason","right_estimated_mps","right_pwm_reason",
                       "left_no_progress_ms","right_no_progress_ms")


def floor_probe_session(link,enc,args,version=1):
    selector=f"FLOOR_PROBE_V{version}"
    adaptive=version==2
    short=adaptive and args.stage=="D1_SHORT"
    fields=FLOOR_PROBE_FIELDS+FLOOR_PROBE_V2_FIELDS if adaptive else FLOOR_PROBE_FIELDS
    stage_num={"D1":"1","D2":"2","D1_SHORT":"3"}[args.stage]
    sustain=(args.left_sustain_pwm,args.right_sustain_pwm) if adaptive and args.run and args.stage=="D2" else ()
    extra_start=(args.pulse_ms,) if adaptive and args.run and args.stage=="D1_SHORT" else sustain
    def status():
        m=link.query(selector,timeout=.15)
        if len(m)!=(18 if adaptive else 14) or m[2:4]!=["META",str(version)]:
            raise RuntimeError(f"Expected {selector} metadata")
        return m

    try:
        initial=status()
    except TimeoutError as exc:
        print(f"[UART] Pre-START read-only GET {selector} timeout ({exc}); retrying once",file=sys.stderr)
        initial=status()
    if not args.run:
        print(json.dumps(dict(result="DRY_RUN",boot_id=int(initial[4]),last_stage=int(initial[6]),
                              state=initial[7],fault=initial[12],requested_stage=args.stage,pwm=args.pwm)))
        return 0
    expected_stage=("0","IDLE") if args.stage in ("D1","D1_SHORT") else ("1","DONE")
    if initial[4]!=str(args.boot_id) or (initial[6],initial[7])!=expected_stage:
        raise RuntimeError("Wrong boot, phase already used, or D1 has not passed in this boot")
    pid=preflight(link,enc)
    if args.pwm>min(float(pid[6]),float(pid[12])):
        raise RuntimeError("PWM exceeds saved MAXPWM for at least one wheel")
    if enc.latest[0]!=args.boot_id or status()[4:]!=initial[4:]:
        raise RuntimeError("FLOOR_PROBE state or boot changed during preflight")
    pre_start_vin=fresh_vin(link) if adaptive and args.stage in ("D1","D1_SHORT","D2") else None
    prefix="floor_probe_v2" if adaptive else "floor_probe"
    path,output=output_file(args.output,f"{prefix}_{args.stage.lower()}")
    rows=[]
    run=None
    meta=None
    reason=""
    with output:
        evidence_fields=("boot_id","run_id","stage","root_fault","result_state","stop_sent","driver_ack",
                         "encoder_stop","host_driver_ack","host_encoder_stop","host_error")
        if adaptive:
            evidence_fields+= ("target_mps","stop_command_esp_ms","stop_return_esp_ms","left_sustain_pwm","right_sustain_pwm","pre_start_vin","pulse_ms")
            if args.stage=="D1_SHORT":
                evidence_fields+= ("pwm","host_stop_command","pulse_start_esp_ms","left_i2c_send_ms","left_i2c_ack_ms","left_lease_ms","left_pulse_done",
                                   "right_i2c_send_ms","right_i2c_ack_ms","right_lease_ms","right_pulse_done",
                                   "pulse_coast_esp_ms","timing_source")
        writer=csv.DictWriter(output,fieldnames=(*fields,*evidence_fields))
        writer.writeheader()
        try:
            run=link.send(selector,"START",args.stage,args.boot_id,args.pwm,"FLOOR_CLEAR_CUTOFF_EXCLUSIVE",*extra_start)
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:
                meta=status()
                if meta[4:7]!=[str(args.boot_id),run,stage_num] or meta[13]!=str(args.pwm):
                    raise RuntimeError("FLOOR_PROBE START was not accepted")
                if sustain and meta[16:18]!=list(map(str,sustain)):
                    raise RuntimeError("FLOOR_PROBE sustain PWM mismatch")
                if meta[7] in ("DONE","FAULT"):break
                if meta[7] not in ("READY","ACTIVE","PULSE_COAST","VERIFY_STOP"):
                    raise RuntimeError("Unexpected FLOOR_PROBE state")
                encoder_ready(enc)
                if meta[7] in ("READY","ACTIVE","PULSE_COAST"):link.send(selector,"HB",run)
                time.sleep(.05)
            else:raise TimeoutError("FLOOR_PROBE session timed out")
        except (Exception,KeyboardInterrupt) as exc:
            reason=str(exc) or type(exc).__name__
        try:
            verify_stop(link)
        except (Exception,KeyboardInterrupt) as exc:
            reason=reason or str(exc) or type(exc).__name__
        try:
            meta=status()
            if run is None or meta[4:7]!=[str(args.boot_id),run,stage_num] or meta[7] not in ("DONE","FAULT"):
                raise RuntimeError("FLOOR_PROBE trace unavailable")
            count=int(meta[8])
            if not 0<=count<=136 or (meta[7]=="DONE" and not count):
                raise RuntimeError("Invalid FLOOR_PROBE sample count")
            for i in range(count):
                seq=link.send("GET",selector,i)
                frame=link.wait_reply(selector,seq,timeout=.2)
                if len(frame)!=5+len(fields) or frame[2:5]!=["ROW",run,str(i)]:
                    raise RuntimeError("Invalid FLOOR_PROBE sample")
                rows.append(dict(zip(fields,frame[5:])))
            if status()[4:]!=meta[4:]:raise RuntimeError("FLOOR_PROBE trace changed")
        except (Exception,KeyboardInterrupt) as exc:
            reason=reason or str(exc) or type(exc).__name__
        timing=None
        if (short and run is not None and meta and meta[4:7]==[str(args.boot_id),run,stage_num]
                and meta[7] in ("DONE","FAULT") and meta[9]=="1"):
            try:
                t=link.query("FLOOR_PROBE_V2_TIMING",timeout=.2)
                if (len(t)!=15 or t[0]!="FLOOR_PROBE_V2_TIMING" or t[2:5]!=[run,stage_num,str(args.pulse_ms)]
                        or any(not v.isascii() or not v.isdecimal() or int(v)>=2**32 for v in t[5:]+meta[14:16])
                        or any(t[i] not in ("0","1") for i in (9,13))):
                    raise RuntimeError("Invalid D1_SHORT firmware timing frame")
                if meta[7]=="DONE":
                    start=int(t[5])
                    left_send,left_ack,right_send,right_ack,coast,stop_at,stop_return=(
                        (int(v)-start) % 2**32 for v in (t[6],t[7],t[10],t[11],t[14],*meta[14:16]))
                    if (meta[13]!=str(args.pwm) or t[8]!=t[4] or t[12]!=t[4] or t[9]!="1" or t[13]!="1"
                            or not left_send<=left_ack<=right_send<=right_ack
                            or max(left_ack-left_send,right_ack-right_send)>25
                            or not right_ack+args.pulse_ms<=coast<=stop_at<120
                            or not stop_at<=stop_return<2**31):
                        raise RuntimeError("Incomplete or inconsistent D1_SHORT firmware pulse timing")
                timing=t
            except Exception as exc:
                reason=reason or str(exc) or type(exc).__name__
        stop=getattr(link,"stop_result",{})
        current=bool(meta and run is not None and meta[4:7]==[str(args.boot_id),run,stage_num])
        evidence=dict(boot_id=args.boot_id,run_id=run,stage=args.stage,
                      root_fault=meta[12] if current else stop.get("fault","UNKNOWN"),
                      result_state=meta[7] if current else "UNKNOWN",
                      stop_sent=int(current and meta[9]=="1"),driver_ack=int(current and meta[10]=="1"),
                      encoder_stop=int(current and meta[11]=="1"),host_driver_ack=int(stop.get("driver_ack",False)),
                      host_encoder_stop=int(stop.get("mechanical",False)),host_error=reason)
        if adaptive:
            evidence.update(target_mps=.05 if args.stage=="D2" else None,
                            stop_command_esp_ms=meta[14] if current else "",stop_return_esp_ms=meta[15] if current else "",
                            left_sustain_pwm=meta[16] if current else "",right_sustain_pwm=meta[17] if current else "",
                            pre_start_vin=f"{pre_start_vin:.3f}" if pre_start_vin is not None else "",
                            pulse_ms=str(args.pulse_ms) if args.stage=="D1_SHORT" else "")
            if args.stage=="D1_SHORT":
                evidence.update(pwm=args.pwm,host_stop_command=int(stop.get("command",False)),
                                pulse_start_esp_ms=timing[5] if timing else "",
                                left_i2c_send_ms=timing[6] if timing else "",
                                left_i2c_ack_ms=timing[7] if timing else "",
                                left_lease_ms=timing[8] if timing else "",
                                left_pulse_done=timing[9] if timing else "",
                                right_i2c_send_ms=timing[10] if timing else "",
                                right_i2c_ack_ms=timing[11] if timing else "",
                                right_lease_ms=timing[12] if timing else "",
                                right_pulse_done=timing[13] if timing else "",
                                pulse_coast_esp_ms=timing[14] if timing else "",
                                timing_source="firmware_inferred_no_pwm_measurement" if timing else "")
        writer.writerows(dict(row,**evidence) for row in rows or [{}])
    passed=(not reason and evidence["root_fault"]=="NONE" and evidence["result_state"]=="DONE" and
            all(evidence[key] for key in ("stop_sent","driver_ack","encoder_stop","host_driver_ack","host_encoder_stop")) and
            bool(stop.get("command")))
    print(json.dumps(dict(result="PASS" if passed else "FAIL",csv=str(path),**evidence)))
    return 0 if passed else 1


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port",default="/dev/ttyAMA0")
    sub=ap.add_subparsers(dest="command",required=True)
    sub.add_parser("status")
    for cmd in ("floor-probe","floor-probe-v2"):
        floor=sub.add_parser(cmd,help="Floor probe, read-only by default")
        floor.add_argument("--stage",choices=("D1","D2","D1_SHORT") if cmd=="floor-probe-v2" else ("D1","D2"),default="D1")
        mode=floor.add_mutually_exclusive_group()
        mode.add_argument("--dry-run",action="store_true",help="Read boot and phase without issuing motor commands (default)")
        mode.add_argument("--run",action="store_true")
        floor.add_argument("--boot-id",type=int)
        floor.add_argument("--pwm",type=int)
        floor.add_argument("--approved-pwm",type=int)
        if cmd=="floor-probe-v2":
            for side in ("left","right"):
                floor.add_argument(f"--{side}-sustain-pwm",type=int,help="Operator-approved experimental D2 sustain limit")
            floor.add_argument("--pulse-ms",type=int,help="Experimental D1_SHORT single hardware pulse duration (30..50 ms)")
            floor.add_argument("--approved-pulse-ms",type=int,help="Explicit operator approval matching --pulse-ms for D1_SHORT")
        for flag in ("on-floor","area-clear","emergency-cutoff-ready","uart-exclusive"):
            floor.add_argument("--"+flag,action="store_true")
        floor.add_argument("--output",default="motor_logs")
    ground=sub.add_parser("ground-test",help="One forward floor test at 0.05 m/s with a 0.10 m travel limit")
    ground.add_argument("--target",type=float,choices=(GROUND_TARGET,.10,.15),default=GROUND_TARGET,
                        help="m/s. Only 0.05 is supported after ground safety approval")
    ground.add_argument("--area-clear",action="store_true",required=True)
    ground.add_argument("--on-floor",action="store_true",required=True)
    ground.add_argument("--emergency-cutoff-ready",action="store_true",required=True)
    ground.add_argument("--breakaway-pwm",type=int,help="Required for 0.05 m/s: one timed breakaway pulse (1–60)")
    ground.add_argument("--breakaway-reviewed",action="store_true",help="Confirm a separate review of the pulse and motor current limit")
    ground.add_argument("--output",default="motor_logs")
    loaded=sub.add_parser("loaded-characterize",help="One approved loaded START on a fixed test stand")
    loaded.add_argument("--side",choices=("left","right"),required=True)
    loaded.add_argument("--start-pwm",type=int,required=True)
    loaded.add_argument("--approved-start-pwm",type=int,required=True,
                        help="Repeat the exact LEFT START PWM approved for this attempt")
    loaded.add_argument("--fixture-checked",action="store_true",required=True,
                        help="Confirm the stand restrains the robot during a single-wheel trial")
    loaded.add_argument("--emergency-cutoff-ready",action="store_true",required=True,
                        help="Confirm the operator can cut motor power immediately")
    loaded.add_argument("--output",default="motor_logs")
    current=sub.add_parser("loaded-current",help="Offline merge of an external current CSV using capture_id and esp_ms")
    current.add_argument("capture",type=Path)
    current.add_argument("sensor",type=Path)
    ram_pi=sub.add_parser("both-pi-ram",help="One bounded forward VEL trial with measured feed-forward anchors")
    ram_pi.add_argument("--target",type=float,choices=(.08,.10),required=True)
    ram_pi.add_argument("--wheels-lifted",action="store_true",required=True)
    ram_pi.add_argument("--output",default="motor_logs")
    start_trace=sub.add_parser("start-trace",help="Read frozen START I2C history; never ARM/STOP/clear")
    start_trace.add_argument("--profile",choices=("LEFT_VEL_TRIAL","RIGHT_VEL_TRIAL"))
    start_trace.add_argument("--run-id",type=int,help="Require the BENCH sequence ID")
    sub.add_parser("vel-trace",help="Export the stopped production VEL control trace as CSV")
    sub.add_parser("hold39-diag",help="Read HOLD39 I2C timing after STOP")
    sub.add_parser("trim38-diag",help="Read first-trim HOLD38 I2C timing after STOP")
    for side in ("left","right"):
        encoder=sub.add_parser(f"encoder-{side}",help=f"Read {side.upper()} encoder counters while stopped")
        encoder.add_argument("--matrix",action="store_true",help="Include the A/B transition matrix and PCNT reference")
        encoder.add_argument("--output",default=None,help="Optional directory to save JSON/CSV artifact")
    encoder_capture=sub.add_parser("encoder-capture",help="Capture A/B hardware edges during a stopped hand-turn test")
    encoder_capture.add_argument("--side",choices=("left","right"),required=True)
    encoder_edges=sub.add_parser("encoder-edges",help="Count RIGHT GPIO4 and GPIO5 independently with PCNT while stopped")
    encoder_edges.add_argument("--edge",choices=("both","rising","falling"),default="both")
    for parser in (encoder_capture,encoder_edges):
        parser.add_argument("--duration-ms",type=int,default=2000)
        parser.add_argument("--output",default="motor_logs")
    motor_diag=sub.add_parser("motor-diag",help="Run physical Motor B diagnostic (CW/CCW) via USB")
    motor_diag.add_argument("--direction",choices=("cw","ccw"),default="cw",help="Motor B rotation direction")
    motor_diag.add_argument("--pwm",type=int,choices=(55,70,85),default=70,help="Diagnostic PWM level")
    motor_diag.add_argument("--duration-ms",type=int,default=800,help="Run duration in ms (200..800)")
    motor_diag.add_argument("--channel",choices=("B",),default="B",help="Channel (only B is supported for direct diagnostic)")
    motor_diag.add_argument("--wheels-lifted",action="store_true",required=True,help="Confirm robot wheels are lifted off ground")
    motor_diag.add_argument("--output",default="motor_logs",help="Directory to save CSV logs")
    pid_test=sub.add_parser("pid-test",help="Run closed-loop PID test on lifted wheel via USB")
    pid_test.add_argument("--side",choices=("left","right"),required=True,help="Wheel side to test")
    pid_test.add_argument("--target",type=float,default=0.06,help="Target speed in m/s (0.01..0.20)")
    pid_test.add_argument("--wheels-lifted",action="store_true",required=True,help="Confirm robot wheels are lifted off ground")
    pid_test.add_argument("--output",default="motor_logs",help="Directory to save CSV logs")
    cfg=sub.add_parser("cfg",help="Read or write PID/motor configuration via CFG command while stopped")
    cfg.add_argument("--read",action="store_true",help="Read and display current PID/control settings without writing")
    cfg.add_argument("--key",choices=SUPPORTED_CFG_KEYS,help="Configuration parameter key supported by firmware")
    cfg.add_argument("--value",type=str,help="Value to write (e.g. numeric)")
    cfg.add_argument("--confirm",action="store_true",help="Explicit confirmation to write value to ESP32 non-volatile NVS flash")
    ack=sub.add_parser("ack-fault",help="Manually acknowledge a recoverable fault; keeps E-stop ON")
    ack.add_argument("--hardware-checked",action="store_true",required=True)
    bench=sub.add_parser("bench")
    bench.add_argument("--side",choices=("left","right"),required=True)
    bench.add_argument("--pwm",type=int,choices=(45,50,60,75,90),required=True)
    bench.add_argument("--repeats",type=int,default=3)
    bench.add_argument("--wheels-lifted",action="store_true",required=True)
    sysid=sub.add_parser("sysid",help="One forward SysId point on one lifted wheel")
    sysid.add_argument("--side",choices=("left","right"),required=True)
    sysid.add_argument("--mode",choices=("breakaway","sustain"),required=True)
    sysid.add_argument("--pwm",type=int,required=True)
    sysid.add_argument("--hold-ms",type=int,choices=(1500,3000),default=1500)
    sysid.add_argument("--wheels-lifted",action="store_true",required=True)
    sysid.add_argument("--output",default="motor_logs/sysid")
    sustain=sub.add_parser("sustain")
    sustain.add_argument("--hold-pwm",type=int,choices=(35,40,45),default=45)
    sustain.add_argument("--wheels-lifted",action="store_true",required=True)
    sustain.add_argument("--output",default="motor_logs")
    for pwm in (39,45):
        right_start=sub.add_parser(f"right-start60-hold{pwm}",
            help=f"Single RIGHT PWM60 START (<=250ms), then PWM{pwm} HOLD; no PID")
        right_start.add_argument("--wheels-lifted",action="store_true",required=True)
        right_start.add_argument("--output",default="motor_logs")
    for pwm in (38,39):
        right_long=sub.add_parser(f"right-start60-hold{pwm}-long",help=f"Single RIGHT PWM60 START then bounded 1500ms HOLD{pwm}")
        right_long.add_argument("--wheels-lifted",action="store_true",required=True)
        right_long.add_argument("--output",default="motor_logs")
    left_long=sub.add_parser("left-start50-hold35-long",help="Single LEFT PWM50 START then bounded 1500ms HOLD35")
    left_long.add_argument("--wheels-lifted",action="store_true",required=True)
    left_long.add_argument("--output",default="motor_logs")
    pwm_control=sub.add_parser("right-pwm38-39-control010",help="Experimental RIGHT 0.10 m/s controller")
    pwm_control.add_argument("--wheels-lifted",action="store_true",required=True)
    pwm_control.add_argument("--output",default="motor_logs")
    first_trim=sub.add_parser("right-start60-trim38-first",help="Trim RIGHT START after one strong encoder sample, then fixed HOLD38")
    first_trim.add_argument("--wheels-lifted",action="store_true",required=True)
    first_trim.add_argument("--output",default="motor_logs")
    left_trim=sub.add_parser("left-start60-trim38-first",help="Trim LEFT START60 after one strong encoder sample, then fixed HOLD38")
    left_trim.add_argument("--wheels-lifted",action="store_true",required=True)
    left_trim.add_argument("--output",default="motor_logs")
    right_ref=sub.add_parser("right-start60-stop-reference", help="RIGHT START60 then STOP command reference; no PID")
    right_ref.add_argument("--wheels-lifted",action="store_true",required=True)
    right_ref.add_argument("--output",default="motor_logs")
    reference=sub.add_parser("stop-reference")
    reference.add_argument("--wheels-lifted",action="store_true",required=True)
    reference.add_argument("--output",default="motor_logs")
    for side in ("left","right"):
        trial=sub.add_parser(f"p-{side}010")
        trial.add_argument("--wheels-lifted",action="store_true",required=True)
        trial.add_argument("--output",default="motor_logs")
    adaptive=sub.add_parser("p-right-adaptive010",help="Opt-in RIGHT PWM60 -> HOLD40 -> continuous-drive feedback V2; baseline unchanged")
    adaptive.add_argument("--wheels-lifted",action="store_true",required=True)
    adaptive.add_argument("--output",default="motor_logs")
    left_vel=sub.add_parser("left-vel010-ram",help="Single LEFT 0.10 m/s PI trial over VEL with START60")
    left_vel.add_argument("--wheels-lifted",action="store_true",required=True)
    left_vel.add_argument("--output",default="motor_logs")
    left_vel.add_argument("--kp",type=int,default=65,help="RAM-only KP, 1..100")
    left_vel.add_argument("--ki",type=int,default=35,help="RAM-only KI, 1..60")
    left_vel.add_argument("--ff",type=int,default=33,help="RAM-only feed-forward PWM, 20..36")
    right_vel=sub.add_parser("right-vel010-ram",help="Single RIGHT 0.10 m/s PI trial over VEL with START60 and HOLD38 handoff")
    right_vel.add_argument("--wheels-lifted",action="store_true",required=True)
    right_vel.add_argument("--output",default="motor_logs")
    both_vel=sub.add_parser("both-vel010-ram",help="One calibrated production VEL trial at 0.10 m/s on both wheels")
    both_vel.add_argument("--wheels-lifted",action="store_true",required=True)
    both_vel.add_argument("--output",default="motor_logs")
    both_vel.add_argument("--production",action="store_true",help="Opt into production VEL and send STOP within 3 s")
    both_vel.add_argument("--watchdog",action="store_true",help="With production, stop heartbeats and verify watchdog STOP")
    for parser in (ram_pi,both_vel):
        parser.add_argument("--phase-a-passes",nargs=2,metavar=("LEFT_CSV","RIGHT_CSV"),
                            help="Successful single-wheel 0.10 m/s PI captures from the same firmware")
    capture=sub.add_parser("pi")
    capture.add_argument("--side",choices=("left","right","both"),required=True)
    capture.add_argument("--target",type=float,choices=(.06,.10,.15),required=True)
    capture.add_argument("--phase",choices=("p-only","pi","mixed"),required=True)
    capture.add_argument("--seconds",type=float,default=4)
    capture.add_argument("--wheels-lifted",action="store_true",required=True)
    for parser in (bench,capture): parser.add_argument("--output",default="motor_logs")
    offline=sub.add_parser("report");offline.add_argument("csv")
    args=ap.parse_args(normalize_port_argv(sys.argv[1:]))
    if args.command=="cfg":
        if not args.read and not args.key:
            ap.error("cfg requires either --read or --key with --value and --confirm")
        if args.key and not args.value:
            ap.error("--key requires --value")
        if args.key and not args.confirm:
            ap.error(f"Writing CFG key '{args.key}' updates non-volatile NVS flash; pass --confirm to proceed")
    if args.command in ("encoder-capture","encoder-edges") and not 100<=args.duration_ms<=3000:
        ap.error("--duration-ms must be 100..3000")
    if args.command=="motor-diag" and not 200<=args.duration_ms<=800:
        ap.error("--duration-ms must be 200..800")
    if args.command=="pid-test" and (not math.isfinite(args.target) or not 0.01<=args.target<=0.20):
        ap.error("--target must be 0.01..0.20 m/s")
    if args.command in ("ground-test","loaded-characterize","floor-probe","floor-probe-v2") and is_usb_port(args.port):
        ap.error(f"{args.command} requires Pi GPIO UART; not unlocked on USB")
    if args.command in ("floor-probe","floor-probe-v2"):
        if args.stage=="D1" and args.pwm is None:args.pwm=70
        d1_pwm_invalid=(args.stage=="D1" and (not 60<=args.pwm<=70 if args.command=="floor-probe-v2" else args.pwm!=70)) or (
            args.stage=="D1_SHORT" and (args.pwm is None or not 60<=args.pwm<=70)
        )
        if args.run and (not all((args.on_floor,args.area_clear,args.emergency_cutoff_ready,args.uart_exclusive)) or
                         args.boot_id is None or not 0<=args.boot_id<2**32 or args.pwm is None or
                         not 1<=args.pwm<=70 or d1_pwm_invalid or args.approved_pwm!=args.pwm):
            ap.error("floor-probe --run requires the boot ID, matching phase PWM approval, and all four safety confirmations")
        if args.command=="floor-probe-v2" and args.run and args.stage=="D1_SHORT" and (
            args.pulse_ms is None or not 30<=args.pulse_ms<=50 or args.approved_pulse_ms!=args.pulse_ms
        ):
            ap.error("V2 D1_SHORT requires --pulse-ms 30..50 and matching --approved-pulse-ms")
        if args.command=="floor-probe-v2" and args.run and args.stage=="D2" and (
            args.pwm>65 or not all(v is not None and 1<=v<=args.pwm for v in (args.left_sustain_pwm,args.right_sustain_pwm))
        ):
            ap.error("V2 D2 requires --pwm <= 65 and approved --left-sustain-pwm and --right-sustain-pwm within the PWM cap")
    if args.command=="loaded-current":
        return attach_loaded_current(args.capture,args.sensor)
    if args.command=="loaded-characterize":
        if not 1<=args.start_pwm<=LOADED_START_CEILING:
            ap.error(f"--start-pwm must be 1..{LOADED_START_CEILING}")
        if args.approved_start_pwm!=args.start_pwm:
            ap.error("--approved-start-pwm must match --start-pwm")
    if args.command=="ground-test":
        if args.target!=GROUND_TARGET:
            ap.error(GROUND_TARGET_LOCKED)
        if args.breakaway_pwm is None or not 1<=args.breakaway_pwm<=60 or not args.breakaway_reviewed:
            ap.error(GROUND_BREAKAWAY_REQUIRED)
    if args.command=="report":
        with open(args.csv,newline="",encoding="utf-8") as f: rows=list(csv.DictReader(f))
        if not rows or any(r.get("fault")!="NONE" or any(v is None or v=="" for v in r.values()) for r in rows):
            raise RuntimeError("Fault/incomplete CSV")
        result=report_capture(rows)
        print(json.dumps(result,indent=2,allow_nan=False))
        if any(r.get("result")=="INCONCLUSIVE" for r in result.values()):return 2
        return 0 if all(r["data_pass"] for r in result.values()) else 1
    if args.command=="bench" and not 1<=args.repeats<=5: ap.error("Repeats must be1..5")
    if args.command=="sysid" and not 1<=args.pwm<=(60 if args.side=="right" else 50):
        ap.error("SysId PWM must be 1–50 LEFT or 1–60 RIGHT")
    if args.command=="sysid" and args.hold_ms==3000 and args.mode!="sustain":
        ap.error("--hold-ms 3000 requires --mode sustain")
    if args.command=="pi" and (not math.isfinite(args.seconds) or not 2<=args.seconds<=8): ap.error("Seconds must be2..8")
    if args.command=="pi" and args.phase=="mixed" and args.side!="both": ap.error("Mixed capture requires --side both")
    if args.command=="left-vel010-ram" and not (1<=args.kp<=100 and 1<=args.ki<=60 and 20<=args.ff<=36):
        ap.error("LEFT PI requires KP 1..100, KI 1..60 and FF 20..36")
    if args.command=="both-vel010-ram" and args.watchdog and not args.production:
        ap.error("--watchdog requires --production")
    if args.command in ("both-pi-ram","both-vel010-ram"):
        try:
            if not args.phase_a_passes:raise RuntimeError("Supply reviewed --phase-a-passes LEFT_CSV RIGHT_CSV")
            check_phase_a_evidence(args.phase_a_passes)
        except RuntimeError as exc:
            print(json.dumps(dict(result="BLOCKED_SAFETY",reason=str(exc))))
            return 3
    validate_port(ap,args.port)
    signal.signal(signal.SIGTERM,interrupted)
    finished=False
    cleanup_attempted=False
    serial_timeout = 0.1 if is_usb_port(args.port) else 0.02
    serial_write_timeout = 0.2 if is_usb_port(args.port) else 0.05
    with serial.Serial(args.port,115200,timeout=serial_timeout,write_timeout=serial_write_timeout,exclusive=True) as port:
        if is_usb_port(args.port):
            time.sleep(0.3)
            port.reset_input_buffer()
        enc=EncoderLog();link=UART(port,observer=enc.observe);link.encoder=enc
        if is_usb_port(args.port):
            link.is_usb = True
        if args.command=="motor-diag":
            return motor_diag_session(link,args.direction,args.pwm,args.duration_ms,args.channel,args.output)
        if args.command=="pid-test":
            return pid_test_session(link,args.side,args.target,args.output)
        if args.command=="cfg":
            return cfg_session(link,args.key,args.value,read_only=args.read)
        if args.command=="encoder-capture":
            return encoder_capture_session(link,args.side,args.duration_ms,args.output)
        if args.command=="encoder-edges":
            return encoder_edge_session(link,args.duration_ms,args.edge,args.output)
        if args.command in ("start-trace","vel-trace","encoder-left","encoder-right","hold39-diag","trim38-diag"):
            tel=telemetry(link.query("TEL",timeout=.3))
            if tel[10]!="1" or any(float(tel[i])!=0 for i in (2,3,6,7)):
                raise RuntimeError("Read diagnostics only after STOP with E-stop ON")
            if args.command=="start-trace":return read_start_trace(link,args.profile,args.run_id)
            if args.command=="vel-trace":return read_vel_trace(link)
            if args.command in ("hold39-diag","trim38-diag"):
                fields=("run_seq","b_success","a_stop_failures_during_hold","b_drive_failures","max_gap_ms",
                        "max_write_ms","min_timer_ms","final_timer_ms","final_b_send_esp_ms","final_b_ack_esp_ms",
                        "max_gap_overrun_ms",
                        "stop_a_send_esp_ms","stop_a_return_esp_ms","stop_a_error",
                        "stop_b_send_esp_ms","stop_b_return_esp_ms","stop_b_error")
                selector="TRIM38_DIAG" if args.command=="trim38-diag" else "HOLD39_DIAG"
                row=link.query(selector,timeout=.3)
                if len(row)!=len(fields)+2:raise RuntimeError("Malformed "+selector)
                print(json.dumps(dict(zip(fields,map(int,row[2:]))),indent=2));return 0
            side="L" if args.command=="encoder-left" else "R"
            selector=f"ENC_{side}_{'AB' if args.matrix else 'DIAG'}"
            row=link.query(selector,timeout=.3)
            if len(row)!=(13 if args.matrix else 9):raise RuntimeError("Malformed "+selector)
            if not args.matrix:
                print(",".join(row))
                if getattr(args,"output",None):
                    is_json = Path(args.output).suffix.lower() == ".json"
                    path,out=output_file(args.output,f"encoder_{args.command.replace('-','_')}", ext=".json" if is_json else ".csv")
                    with out:
                        fields = ("selector", "seq", "irq_a", "irq_b", "valid", "invalid", "same", "ticks", "esp_ms")
                        if is_json:
                            out.write(json.dumps(dict(zip(fields, row)), indent=2)+"\n")
                        else:
                            w = csv.writer(out)
                            w.writerow(fields)
                            w.writerow(row)
                    print(f"Saved: {path}",file=sys.stderr)
                return 0
            irq_a,irq_b,valid,invalid,same,ticks,esp_ms,ab,pcnt_error,pcnt=map(int,row[2:12])
            packed=row[12]
            if not 0<=ab<=3 or len(packed)!=128 or any(c not in "0123456789abcdef" for c in packed):
                raise RuntimeError("Malformed "+selector)
            matrix=[int(packed[i:i+8],16) for i in range(0,len(packed),8)]
            report_dict=dict(side=side,esp_ms=esp_ms,ab=f"{ab:02b}",irq_a=irq_a,irq_b=irq_b,
                             valid=valid,invalid=invalid,same=same,isr_ticks=ticks,
                             pcnt_ticks=None if pcnt_error else pcnt,pcnt_error=pcnt_error,
                             transitions=[matrix[i:i+4] for i in range(0,16,4)])
            print(json.dumps(report_dict,indent=2))
            if getattr(args,"output",None):
                is_csv = Path(args.output).suffix.lower() == ".csv"
                path,out=output_file(args.output,f"encoder_{args.command.replace('-','_')}", ext=".csv" if is_csv else ".json")
                with out:
                    if is_csv:
                        flat_row = dict(
                            side=side, esp_ms=esp_ms, ab=f"{ab:02b}", irq_a=irq_a, irq_b=irq_b,
                            valid=valid, invalid=invalid, same=same, isr_ticks=ticks,
                            pcnt_ticks=pcnt if not pcnt_error else "", pcnt_error=pcnt_error,
                            packed_matrix=packed
                        )
                        w = csv.DictWriter(out, fieldnames=list(flat_row.keys()))
                        w.writeheader()
                        w.writerow(flat_row)
                    else:
                        out.write(json.dumps(report_dict,indent=2)+"\n")
                print(f"Saved: {path}",file=sys.stderr)
            return 0
        if args.command=="status":
            rows={name:link.query(name,timeout=.3) for name in ("FW","TEL","VIN","DIAG","PID")}
            for name,row in rows.items(): print(",".join(row))
            if is_usb_port(args.port):
                usb_row = link.query("USB","STATUS",timeout=.3)
                print(",".join(usb_row))
                row=telemetry(link.query("TEL",timeout=.15))
                return 0 if row[10]=="1" and row[11] in ("NONE","STARTUP_ESTOP") and row[13]=="0" and rows["VIN"][3:]==["1","0"] else 1
            print(",".join(read_wheel_cpr(link)))
            time.sleep(.10)
            row=telemetry(link.query("TEL",timeout=.15))
            initialize_encoder(link)
            encoder_ready(enc)
            return 0 if row[10]=="1" and row[11] in ("NONE","STARTUP_ESTOP") and row[13]=="0" and rows["VIN"][3:]==["1","0"] else 1
        if args.command=="ack-fault":return acknowledge_fault(link,enc)
        if args.command=="ground-test":return ground_test_session(link,enc,args.output,args.breakaway_pwm,target=args.target)
        if args.command=="floor-probe":return floor_probe_session(link,enc,args)
        if args.command=="floor-probe-v2":return floor_probe_session(link,enc,args,version=2)
        if args.command=="loaded-characterize":
            return ground_test_session(link,enc,args.output,args.start_pwm,args.side,
                                       approved_start_pwm=args.approved_start_pwm)
        if args.command=="both-pi-ram":return ram_pi_session(link,enc,args.output,args.target)
        if args.command in ("p-left010","p-right010"):return p_trial_session(link,enc,args.output,"left" if args.command=="p-left010" else "right")
        if args.command=="p-right-adaptive010":return p_trial_session(link,enc,args.output,"right",adaptive=True)
        if args.command=="left-vel010-ram":
            return p_trial_session(link,enc,args.output,"left",vel=True,pi_gains=(args.kp,args.ki,args.ff))
        if args.command=="right-vel010-ram":
            return p_trial_session(link,enc,args.output,"right",vel=True,pi_gains=(65,35,38))
        if args.command=="both-vel010-ram":
            return both_cal_vel_session(link,enc,args.output,args.production,args.watchdog)
        if args.command=="right-start60-hold45":return profile_session(link,enc,args.output,45,right=True)
        if args.command=="right-start60-hold39":return profile_session(link,enc,args.output,39,right=True)
        if args.command=="right-start60-hold39-long":return profile_session(link,enc,args.output,39,right=True,long_hold=True)
        if args.command=="right-start60-hold38-long":return profile_session(link,enc,args.output,38,right=True,long_hold=True)
        if args.command=="sysid":
            return profile_session(link,enc,args.output,args.pwm,right=args.side=="right",long_hold=True,
                                   sysid=args.mode,hold_ms=args.hold_ms)
        if args.command=="left-start50-hold35-long":return profile_session(link,enc,args.output,35,long_hold=True)
        if args.command=="right-pwm38-39-control010":return profile_session(link,enc,args.output,38,right=True,long_hold=True,pwm_control=True)
        if args.command in ("right-start60-trim38-first","left-start60-trim38-first"):
            return profile_session(link,enc,args.output,38,right=args.command.startswith("right"),long_hold=True,pwm_control=True,first_trim=True)
        if args.command=="right-start60-stop-reference":return profile_session(link,enc,args.output,0,right=True)
        if args.command=="stop-reference":return profile_session(link,enc,args.output,0)
        if args.command=="sustain":return profile_session(link,enc,args.output,args.hold_pwm)
        try:
            preflight(link,enc) # No CSV until preflight succeeds.
            path,output=output_file(args.output,args.command+"_"+args.side)
            print("CSV:",path)
            with output:
                rawwriter=csv.writer(output)
                capture_fields=BENCH_FIELDS if args.command=="bench" else FIELDS+ENC_FIELDS
                rawwriter.writerow([*capture_fields,"event","stop_command","driver_ack","mechanical_stop"])
                writer=EvidenceWriter(rawwriter)
                try:
                    if args.command=="bench":
                        finals=[]
                        for n in range(args.repeats):
                            finals.append(run_pwm(link,enc,args.side,args.pwm,800,writer,output.flush))
                            if n+1<args.repeats:
                                until=time.monotonic()+2
                                while time.monotonic()<until: verify_stop(link)
                        if args.repeats>=3 and (max(finals)-min(finals))/statistics.mean(finals)>.20:
                            raise RuntimeError("Repeatability spread exceeds20%")
                        print("REPEATABILITY DATA PASS" if args.repeats>=3 else "SINGLE RUN ONLY; repeatability unproven")
                    else: record(link,enc,args.side,args.target,args.seconds,args.phase,writer,output.flush)
                    # Both run_pwm() and record() return only after verified STOP.
                    writer.confirm();output.flush();finished=True
                except BaseException as exc:
                    cleanup_attempted=True
                    cleanup_preserving(link,exc)
                    # Fault rows intentionally cannot pass the offline analyzer.
                    row=[""]*len(capture_fields)
                    row[capture_fields.index("fault")]=str(exc) or type(exc).__name__
                    stop=getattr(link,"stop_result",{})
                    rawwriter.writerow([*row,"ERROR",int(stop.get("command",False)),
                                        int(stop.get("driver_ack",False)),int(stop.get("mechanical",False))])
                    output.flush();raise
            if args.command=="pi":
                with path.open(newline="",encoding="utf-8") as f: result=analyze(list(csv.DictReader(f)))
                print(json.dumps(result,indent=2));return 0 if all(v["data_pass"] for v in result.values()) else 1
        finally:
            if not finished and not cleanup_attempted:
                cleanup_preserving(link,sys.exc_info()[1])
    return 0

if __name__=="__main__":
    try: sys.exit(main())
    except (Exception,KeyboardInterrupt) as exc:
        print("FAIL:",str(exc) or "interrupted",file=sys.stderr);sys.exit(1)
