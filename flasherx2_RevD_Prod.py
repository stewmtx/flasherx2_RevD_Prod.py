#!/usr/bin/env python3
# File: /home/mikes/stewart/TrojanHorse/stewart/flasherx2_RevD_Prod.py
# Purpose: Production-fast AL5887 + OPT4060 tester using baked ABS windows and optional baked channel-map.
# - Simultaneous per-tuple drive (both LED pairs together)
# - Colors: RED, GREEN, BLUE, WHITE
# - Brightness: 0x40, 0x80, 0xFF
# - Latency measured (not gated)
# -         Latency measures the time between:
# -         (1) The instant we issue the LED ON write commands, and
# -         (2) The instant the OPT4060 sees enough ?lin rise on the sensor�s dominant color channel to exceed a brightness threshold appropriate for the brightness (0x40, 0x80, 0xFF).
# -         It is purely a perceived light-on detection delay, not an electrical timing.
# -         Latency does NOT measure:
# -         I�C bus turnaround,
# -         GPIO timing,
# -         OPT4060 conversion time directly.
# - Gates: ?lin_min, color-dominance ratio (RED as before; GREEN/BLUE=1.20), ABS windows (from your bootstrap)
# - If BAKED_MAP is provided: no pre-test light. If empty: learns map once, then runs.
# - First sweep diagnostic prints per-channel ?lin arrays for quick mapping sanity check.
# - CR3: Operator popup (Tkinter) and plain-English failure messages.
# - CR4: ABS window fix (raise BLUE/GREEN 0xFF caps to 60M, remove RED ABS); banner shows RevD.
# - CR5: Residual-after-OFF now GATES overall result (hard FAIL when residual > OFF_RESIDUAL_LIN).

import time, csv, os, math, statistics as st
from datetime import datetime
from smbus2 import SMBus, i2c_msg

# --- UI (CR3) ---
import tkinter as tk
from tkinter import ttk

# ------------- RIG (your two chambers) -------------
SENSORS = [
    (0x45, (9, 0), "0x45"),
    (0x44, (3, 6), "0x44"),
]

# Provide baked channel-map here to avoid any pre-test light.
# If left empty, the script will learn the map once (quick RGB@0x80 per sensor) and then proceed.
BAKED_MAP = {
    0x45: {"R": 0, "G": 1, "B": 2, "C": 3},
    0x44: {"R": 0, "G": 1, "B": 2, "C": 3},
}

# ===== ABS windows (CR4: raise GREEN/BLUE @0xFF caps; remove RED ABS) =====
ABS_LIN_WINDOWS = {
    # 0x44 BLUE
    (0x44, "BLUE", 0x40): (189657, 442534),
    (0x44, "BLUE", 0x80): (974556, 1809891),
    (0x44, "BLUE", 0xff): (16948224, 60000000),

    # 0x44 GREEN
    (0x44, "GREEN", 0x40): (217488, 507471),
    (0x44, "GREEN", 0x80): (1265241, 2349734),
    (0x44, "GREEN", 0xff): (22223616, 60000000),

    # 0x45 BLUE
    (0x45, "BLUE", 0x40): (222432, 519007),
    (0x45, "BLUE", 0x80): (1173849, 2180006),
    (0x45, "BLUE", 0xff): (20822016, 60000000),

    # 0x45 GREEN
    (0x45, "GREEN", 0x40): (345888, 807072),
    (0x45, "GREEN", 0x80): (1623820, 3015667),
    (0x45, "GREEN", 0xff): (25648128, 60000000),

    # NOTE: RED ABS windows intentionally omitted per CR4; RED gates on ?lin + ratio only.
}
# =====================================================

# First-sweep diagnostics: print ?lin arrays once per (sensor,color,br)
PRINT_FIRST_SWEEP_DELTAS = True

# Output CSV
STAMP   = datetime.now().strftime('%Y%m%d_%H%M%S')
OUT_CSV = f"/home/mikes/stewart/TrojanHorse/stewart/flasherx2_RevD_Prod_{STAMP}.csv"

# ------------- AL5887 -------------
BUS_LED  = 1
ADDR_LED = 0x30

def REG_RGB_BRIGHT(n): return 0x08 + n
def REG_R(n):          return 0x15 - 1 + 3*n  # 0x14 + 3n
def REG_G(n):          return 0x16 - 1 + 3*n  # 0x15 + 3n
def REG_B(n):          return 0x17 - 1 + 3*n  # 0x16 + 3n

def _rd8(bus, addr, reg):
    return bus.read_byte_data(addr, reg & 0xFF) & 0xFF

def _wr8(bus, addr, reg, val, verify=True, label=""):
    bus.write_byte_data(addr, reg & 0xFF, val & 0xFF)
    if verify:
        rb = _rd8(bus, addr, reg)
        if rb != (val & 0xFF):
            raise RuntimeError(f"AL5887 write-verify FAILED reg 0x{reg:02X} = 0x{val:02X}, read 0x{rb:02X} {label}")

def _rd_block_any(bus, addr, start_reg, length):
    w = i2c_msg.write(addr, [start_reg & 0xFF])
    r = i2c_msg.read(addr, length)
    bus.i2c_rdwr(w, r)
    return list(r)

def _wr_burst_any(bus, addr, start_reg, data_list):
    reg = start_reg & 0xFF
    data = [d & 0xFF for d in data_list]
    i = 0
    while i < len(data):
        chunk = data[i:i+16]
        bus.i2c_rdwr(i2c_msg.write(addr, [reg] + chunk))
        reg += len(chunk)
        i += len(chunk)
    rb = _rd_block_any(bus, addr, start_reg, len(data_list))
    if rb != [d & 0xFF for d in data_list]:
        raise RuntimeError(f"AL5887 burst verify FAILED @{start_reg:02X}: wrote {data_list}, read {rb}")

def led_off_all(bus, addr):
    _wr_burst_any(bus, addr, 0x08, [0x00]*12)  # BRIGHT=0
    _wr_burst_any(bus, addr, 0x14, [0x00]*36)  # RGB=0

def al5887_init(busno, addr, global_dim=0x20):
    with SMBus(busno) as b:
        b.write_byte_data(addr, 0x38, 0xFF)     # RESET (WO)
        _wr8(b, addr, 0x00, 0x40, True, "CHIP_EN")
        _wr8(b, addr, 0x66, global_dim & 0x3F, True, "GLOBAL_DIM")
        led_off_all(b, addr)

def set_pair_color(bus, addr, idx_pair, rgb, br):
    r,g,bv = rgb
    for n in idx_pair:
        _wr8(bus, addr, REG_R(n), r,  True)
        _wr8(bus, addr, REG_G(n), g,  True)
        _wr8(bus, addr, REG_B(n), bv, True)
        _wr8(bus, addr, REG_RGB_BRIGHT(n), br, True)

# ------------- OPT4060 -------------
BUS_CANDIDATES = [3, 1, 0, 2]

def _sns_rd16(bus, addr, reg):
    data = bus.read_i2c_block_data(addr, reg & 0xFF, 2)
    return ((data[0] & 0xFF) << 8) | (data[1] & 0xFF)

def _sns_wr16(bus, addr, reg, word, verify=True):
    msb = (word >> 8) & 0xFF
    lsb = word & 0xFF
    bus.write_i2c_block_data(addr, reg & 0xFF, [msb, lsb])
    if verify:
        rb = _sns_rd16(bus, addr, reg)
        if rb != (word & 0xFFFF):
            raise RuntimeError(f"OPT4060 write-verify FAILED reg 0x{reg:02X} = 0x{word:04X}, read 0x{rb:04X}")

def _sns_rd_result_word(bus, addr, base):
    w0 = _sns_rd16(bus, addr, base)
    w1 = _sns_rd16(bus, addr, base+1)
    exp  = (w0 >> 12) & 0xF
    ms12 = w0 & 0x0FFF
    ls8  = (w1 >> 8) & 0xFF
    cnt  = (w1 >> 4) & 0xF
    mant = ((ms12 & 0x0FFF) << 8) | (ls8 & 0xFF)
    return exp, mant, cnt

def _linear(exp, mant):
    return mant << exp

def sns_find_and_init(addr):
    for busno in BUS_CANDIDATES:
        try:
            with SMBus(busno) as b:
                _ = _sns_rd16(b, addr, 0x0A)
                # RANGE=Auto(12), CONV=12.7ms(5), MODE=Continuous(3), LATCH=1 -> 0x3178
                _sns_wr16(b, addr, 0x0A, (12 << 10) | (5 << 6) | (3 << 4) | (1 << 3), True)
                return busno
        except Exception:
            pass
    raise RuntimeError(f"OPT4060 0x{addr:02X} not found on candidate I2C buses.")

def sns_read_all_once(busno, addr):
    with SMBus(busno) as b:
        ch = []
        for i in range(4):
            ch.append(_sns_rd_result_word(b, addr, 0x00 + 2*i))
        return ch

def sns_read_all_robust(busno, addr):
    _ = sns_read_all_once(busno, addr)   # discard 1st
    time.sleep(0.015)
    frames = []
    for _i in range(3):
        ch = sns_read_all_once(busno, addr)
        lin = [(_linear(e,m), c) for (e,m,c) in ch]
        frames.append(lin)
        time.sleep(0.015)
    med = []
    for i in range(4):
        med.append(int(st.median([frames[k][i][0] for k in range(3)])))
    return med

# ------------- LIMITS -------------
MIN_DELTA_LIN = {
    "RED":   {0x40:  5_000, 0x80:  40_000, 0xFF: 200_000},
    "GREEN": {0x40:  5_000, 0x80:  40_000, 0xFF: 200_000},
    "BLUE":  {0x40:  5_000, 0x80:  40_000, 0xFF: 200_000},
    "WHITE": {0x40: 20_000, 0x80: 120_000, 0xFF: 400_000},
}
SAT_LIN_THRESHOLD = 60_000_000

DOM_RATIO_DEFAULTS = {
    ("RED",   "global"):  {0x40: 1.55, 0x80: 1.55, 0xFF: 1.55},
    ("GREEN", "global"):  {0x40: 1.20, 0x80: 1.20, 0xFF: 1.20},
    ("BLUE",  "global"):  {0x40: 1.20, 0x80: 1.20, 0xFF: 1.20},
}
DOM_RATIO_RED_0x44 = {0x40: 1.48, 0x80: 1.48, 0xFF: 1.50}

def needed_ratio(sensor_addr, color, br):
    if color == "WHITE": return None
    if color == "RED" and sensor_addr == 0x44:
        return DOM_RATIO_RED_0x44[br]
    return DOM_RATIO_DEFAULTS[(color, "global")][br]

# ------------- Latency (measure-only) -------------
LAT_POLL_INTERVAL_S = 0.002
LAT_TIMEOUT_S       = 0.300
TURN_ON_THRESH = {0x40: 3_000, 0x80: 10_000, 0xFF: 30_000}

# Residual after OFF (CR5: now gates)
OFF_RESIDUAL_LIN = 2_000  # plain-English "did not turn off" threshold

# ------------- Mapping -------------
def learn_channel_map_quick(bled, sensor_objs):
    seq = [("RED",(0xFF,0x00,0x00)), ("GREEN",(0x00,0xFF,0x00)), ("BLUE",(0x00,0x00,0xFF))]
    mapping = {}
    for s in sensor_objs:
        addr, pair, header, busno = s["addr"], s["pair"], s["header"], s["bus"]
        deltas = {}
        for name, rgb in seq:
            led_off_all(bled, ADDR_LED); time.sleep(0.02)
            pre = sns_read_all_robust(busno, addr)
            set_pair_color(bled, ADDR_LED, pair, rgb, 0x80)
            time.sleep(0.03)
            post = sns_read_all_robust(busno, addr)
            dlin = [max(post[i]-pre[i],0) for i in range(4)]
            deltas[name] = dlin
        rvec, gvec, bvec = deltas["RED"], deltas["GREEN"], deltas["BLUE"]
        r_idx = int(max(range(4), key=lambda i: rvec[i]))
        g_idx = int(max(range(4), key=lambda i: gvec[i]))
        b_idx = int(max(range(4), key=lambda i: bvec[i]))
        chosen = {r_idx, g_idx, b_idx}
        if len(chosen) < 3:
            def best(vec, forbid=set()):
                cand = [(vec[i], i) for i in range(4) if i not in forbid]
                cand.sort(reverse=True)
                return cand[0][1] if cand else 0
            used=set()
            r_idx = best(rvec, used); used.add(r_idx)
            g_idx = best(gvec, used); used.add(g_idx)
            b_idx = best(bvec, used); used.add(b_idx)
            chosen = {r_idx, g_idx, b_idx}
        remaining = [i for i in range(4) if i not in chosen]
        if remaining:
            c_idx = int(max(remaining, key=lambda i: min(rvec[i], gvec[i], bvec[i])))
        else:
            mins = [min(rvec[i], gvec[i], bvec[i]) for i in range(4)]
            c_idx = int(max(range(4), key=lambda i: mins[i]))
        mapping[addr] = {"R": r_idx, "G": g_idx, "B": b_idx, "C": c_idx}
        led_off_all(bled, ADDR_LED)
        print(f"MAP {header}: {mapping[addr]}")
    return mapping

# ------------- Helpers (messages) -------------
def color_name_from_channels(Rv, Gv, Bv):
    vals = {"RED": Rv, "GREEN": Gv, "BLUE": Bv}
    top = sorted(vals.items(), key=lambda kv: kv[1], reverse=True)
    t1, v1 = top[0]
    t2, v2 = top[1]
    if v1 == 0 and v2 == 0:
        return "OFF"
    if v2 == 0 or (v1 / max(1, v2)) >= 1.6:
        return t1
    pair = {t1, t2}
    if pair == {"RED","GREEN"}: return "YELLOW"
    if pair == {"GREEN","BLUE"}: return "CYAN"
    if pair == {"RED","BLUE"}: return "MAGENTA"
    return "MIXED"

def human_fail_messages(sensor_header, led_pair, color, br, ch_map, dlin, mins, abs_windows, ratio_obs, ratio_need, saturated):
    msgs = []
    R,G,B,C = ch_map["R"], ch_map["G"], ch_map["B"], ch_map["C"]
    ledA, ledB = led_pair

    if color in ("RED","GREEN","BLUE"):
        exp_idx = {"RED":R, "GREEN":G, "BLUE":B}[color]
        dom_val = dlin[exp_idx]
        if dom_val < mins[color][br]:
            if dom_val < 1000:
                msgs.append(f"LED {ledA}/{ledB} {color} @0x{br:02X} did not illuminate (?lin {dom_val} < {mins[color][br]} floor)")
            else:
                msgs.append(f"LED {ledA}/{ledB} {color} @0x{br:02X} too dim (?lin {dom_val} < {mins[color][br]} min)")
        key = (int(sensor_header,16), color, br) if isinstance(sensor_header,str) and sensor_header.startswith("0x") else (sensor_header, color, br)
        if key in abs_windows:
            lo, hi = abs_windows[key]
            if dom_val < lo:
                msgs.append(f"LED {ledA}/{ledB} {color} @0x{br:02X} too dim (?lin {dom_val} < {lo} min)")
            if dom_val > hi:
                msgs.append(f"LED {ledA}/{ledB} {color} @0x{br:02X} too bright (?lin {dom_val} > {hi} max)")
        if ratio_need is not None and not saturated and ratio_obs is not None and ratio_obs < ratio_need:
            Rv, Gv, Bv = dlin[R], dlin[G], dlin[B]
            meas = color_name_from_channels(Rv, Gv, Bv)
            if meas == color:
                meas = "MIXED"
            msgs.append(f"LED {ledA}/{ledB} expected {color} but measured {meas} (ratio {ratio_obs:.2f} < {ratio_need:.2f})")

    elif color == "WHITE":
        Rv,Gv,Bv = dlin[R], dlin[G], dlin[B]
        floor = mins["WHITE"][br]
        if Rv < floor: msgs.append(f"LED {ledA}/{ledB} WHITE @0x{br:02X}: RED too dim (?lin {Rv} < {floor} min)")
        if Gv < floor: msgs.append(f"LED {ledA}/{ledB} WHITE @0x{br:02X}: GREEN too dim (?lin {Gv} < {floor} min)")
        if Bv < floor: msgs.append(f"LED {ledA}/{ledB} WHITE @0x{br:02X}: BLUE too dim (?lin {Bv} < {floor} min)")
    return msgs

def measure_latencies_multi(sensor_objs, dom_idx_by_sensor, baselines_by_sensor, threshold_lin):
    start = time.perf_counter()
    lat = {s["addr"]: None for s in sensor_objs}
    done = {s["addr"]: False for s in sensor_objs}
    while (time.perf_counter() - start) < LAT_TIMEOUT_S:
        for s in sensor_objs:
            a = s["addr"]
            if done[a] or a not in dom_idx_by_sensor:
                continue
            cur = sns_read_all_once(s["bus"], a)
            lin = [(_linear(e,m)) for (e,m,_) in cur]
            ch_idx = dom_idx_by_sensor[a]
            delta = max(lin[ch_idx] - baselines_by_sensor[a][ch_idx], 0)
            if delta >= threshold_lin:
                lat[a] = (time.perf_counter() - start) * 1000.0
                done[a] = True
        if all(done[a] or (a not in dom_idx_by_sensor) for a in done):
            break
        time.sleep(LAT_POLL_INTERVAL_S)
    return lat

def assess_tuple(sensor_addr, ch_map, color, br, dlin, abs_windows):
    R,G,B,C = ch_map["R"], ch_map["G"], ch_map["B"], ch_map["C"]
    saturated = any(x >= 60000000 for x in dlin)

    if color != "WHITE":
        dom_idx = {"RED": R, "GREEN": G, "BLUE": B}[color]
        dom = dlin[dom_idx]
        peers = [dlin[i] for i in range(4) if i not in (dom_idx, C)]
        next_best = max(peers) if peers else 1
        ratio = (dom / max(next_best,1)) if next_best > 0 else float('inf')
        ok = (dom >= MIN_DELTA_LIN[color][br]) and (ratio >= needed_ratio(sensor_addr, color, br) or saturated)
        abs_ok = True
        key = (sensor_addr, color, br)
        if key in abs_windows:
            lo, hi = abs_windows[key]
            abs_ok = (lo <= dom <= hi)
            ok = ok and abs_ok
        details = {"dom":dom, "next":next_best, "ratio":ratio, "abs_ok":abs_ok, "saturated":saturated}
        return ok, details
    else:
        Rv,Gv,Bv = dlin[R], dlin[G], dlin[B]
        ok = all(v >= MIN_DELTA_LIN["WHITE"][br] for v in (Rv,Gv,Bv))
        if not ok and br == 0xFF and saturated:
            ok = sum(v >= MIN_DELTA_LIN["WHITE"][br] for v in (Rv,Gv,Bv)) >= 2
        details = {"R":Rv, "G":Gv, "B":Bv, "abs_ok": True, "saturated":saturated}
        return ok, details

def run_tuple_simul(bled, sensor_objs, chmap_by_addr, name, rgb, br, writer, first_sweep_seen, fail_msgs):
    # 1) Off + baselines
    led_off_all(bled, ADDR_LED); time.sleep(0.02)
    bases = {s["addr"]: sns_read_all_robust(s["bus"], s["addr"]) for s in sensor_objs}

    # 2) Drive both pairs simultaneously
    for s in sensor_objs:
        set_pair_color(bled, ADDR_LED, s["pair"], rgb, br)

    # 3) Latency (measure-only)
    dom_idx_by_sensor = {}
    for s in sensor_objs:
        cm = chmap_by_addr[s["addr"]]
        dom_idx_by_sensor[s["addr"]] = {"RED": cm["R"], "GREEN": cm["G"], "BLUE": cm["B"]}.get(name, cm["C"])
    lat_ms_by_sensor = measure_latencies_multi(sensor_objs, dom_idx_by_sensor, bases, TURN_ON_THRESH[br])

    overall_ok = True

    # 4) Post + evaluate/log
    time.sleep(0.03)
    for s in sensor_objs:
        addr, pair, header, busno = s["addr"], s["pair"], s["header"], s["bus"]
        post = sns_read_all_robust(busno, addr)
        pre  = bases[addr]
        dlin = [max(post[i]-pre[i], 0) for i in range(4)]

        # Optional one-time diagnostic per tuple
        diag_key = (addr, name, br)
        if PRINT_FIRST_SWEEP_DELTAS and diag_key not in first_sweep_seen:
            print(f"DIAG ?lin 0x{addr:02X} {name}@{hex(br)}: {dlin}")
            first_sweep_seen.add(diag_key)

        ok, info = assess_tuple(addr, chmap_by_addr[addr], name, br, dlin, ABS_LIN_WINDOWS)
        overall_ok = overall_ok and ok
        lat_ms = lat_ms_by_sensor.get(addr, None)
        lat_txt = f"{lat_ms:.2f}ms" if lat_ms is not None else "N/A"

        # Existing concise console + CSV
        if name == "WHITE":
            print(f"{header} {name}@0x{br:02x}: {'PASS' if ok else 'FAIL'}  R={info['R']} G={info['G']} B={info['B']}  lat={lat_txt}")
            writer.writerow({"sensor": f"0x{addr:02X}", "pair": f"{pair[0]},{pair[1]}",
                             "color": name, "brightness": f"0x{br:02X}",
                             "ratio": "inf", "dom": info['R']+info['G']+info['B'], "next": "",
                             "latency_ms": f"{lat_ms:.3f}" if lat_ms is not None else "N/A",
                             "pass": "PASS" if ok else "FAIL",
                             "map_R": chmap_by_addr[addr]["R"], "map_G": chmap_by_addr[addr]["G"],
                             "map_B": chmap_by_addr[addr]["B"], "map_C": chmap_by_addr[addr]["C"]})
        else:
            rtxt = f"{info['ratio']:.2f}" if math.isfinite(info['ratio']) else "inf"
            abs_txt = "" if info["abs_ok"] else " ABS_FAIL"
            need = needed_ratio(addr,name,br)
            print(f"{header} {name}@0x{br:02x}: {'PASS' if ok else 'FAIL'}{abs_txt}  dom={info['dom']} next={info['next']} ratio={rtxt}/{(need if need else 0):.2f}  lat={lat_txt}")
            writer.writerow({"sensor": f"0x{addr:02X}", "pair": f"{pair[0]},{pair[1]}",
                             "color": name, "brightness": f"0x{br:02X}",
                             "ratio": f"{info['ratio']:.6f}" if math.isfinite(info['ratio']) else "inf",
                             "dom": info['dom'], "next": info['next'],
                             "latency_ms": f"{lat_ms:.3f}" if lat_ms is not None else "N/A",
                             "pass": "PASS" if ok else "FAIL",
                             "map_R": chmap_by_addr[addr]["R"], "map_G": chmap_by_addr[addr]["G"],
                             "map_B": chmap_by_addr[addr]["B"], "map_C": chmap_by_addr[addr]["C"]})

        # --- CR3: Build human-readable failure reasons (no gating change here) ---
        ratio_obs = None
        ratio_need = None
        if name != "WHITE":
            R,G,B,C = chmap_by_addr[addr]["R"], chmap_by_addr[addr]["G"], chmap_by_addr[addr]["B"], chmap_by_addr[addr]["C"]
            dom_idx = {"RED": R, "GREEN": G, "BLUE": B}[name]
            peers = [dlin[i] for i in range(4) if i not in (dom_idx, C)]
            next_best = max(peers) if peers else 1
            ratio_obs = (dlin[dom_idx] / max(1, next_best)) if next_best > 0 else float('inf')
            ratio_need = needed_ratio(addr, name, br)

        msgs = human_fail_messages(header, pair, name, br, chmap_by_addr[addr], dlin,
                                   MIN_DELTA_LIN, ABS_LIN_WINDOWS, ratio_obs, ratio_need, info.get("saturated", False))
        for m in msgs:
            fail_msgs.append(f"{header}: {m}")

    # 5) Off + residual check (CR5: RESIDUAL GATES)
    led_off_all(bled, ADDR_LED); time.sleep(0.02)
    for s in sensor_objs:
        addr, pair, header, busno = s["addr"], s["pair"], s["header"], s["bus"]
        off_read = sns_read_all_robust(busno, addr)
        time.sleep(0.01)
        off_read2 = sns_read_all_robust(busno, addr)
        dlin_off = [abs(off_read2[i] - off_read[i]) for i in range(4)]
        R,G,B,C = chmap_by_addr[addr]["R"], chmap_by_addr[addr]["G"], chmap_by_addr[addr]["B"], chmap_by_addr[addr]["C"]
        for ch_name, idx in (("RED",R),("GREEN",G),("BLUE",B)):
            if dlin_off[idx] > OFF_RESIDUAL_LIN:
                fail_msgs.append(f"{header}: LED {pair[0]}/{pair[1]} residual light after OFF on {ch_name} (?lin {dlin_off[idx]} > {OFF_RESIDUAL_LIN})")
                overall_ok = False  # <-- CR5: hard FAIL on residual

    return overall_ok

# ------------- Single production run (CR3 wrapper) -------------
def single_run(prepared, chmap_by_addr):
    seq = [("RED",(0xFF,0x00,0x00)), ("GREEN",(0x00,0xFF,0x00)), ("BLUE",(0x00,0x00,0xFF)), ("WHITE",(0xFF,0xFF,0xFF))]
    br_steps = [0x40, 0x80, 0xFF]

    os.makedirs(os.path.dirname(OUT_CSV), exist_ok=True)
    first_sweep_seen = set()
    fail_msgs = []
    overall = True

    with open(OUT_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=[
            "sensor","pair","color","brightness","latency_ms","pass",
            "ratio","dom","next","map_R","map_G","map_B","map_C"
        ])
        writer.writeheader()
        with SMBus(BUS_LED) as bled:
            for name, rgb in seq:
                for br in br_steps:
                    ok = run_tuple_simul(bled, prepared, chmap_by_addr, name, rgb, br, writer, first_sweep_seen, fail_msgs)
                    overall = overall and ok
        with SMBus(BUS_LED) as bled:
            led_off_all(bled, ADDR_LED)

    print("\nCSV ->", OUT_CSV)
    return overall, fail_msgs

# ------------- Popup (CR3) -------------
def show_result_popup(overall_pass, failures):
    root = tk.Tk()
    root.title("AL5887 + OPT4060 � Production Result (RevD)")
    root.geometry("700x480")
    bg = "#127a12" if overall_pass else "#8b1a1a"
    fg = "white"
    root.configure(bg=bg)
    root.attributes("-topmost", True)

    frame = tk.Frame(root, bg=bg)
    frame.pack(fill="both", expand=True, padx=18, pady=18)

    title = tk.Label(frame, text=("PASS" if overall_pass else "FAIL"), font=("Segoe UI", 36, "bold"), bg=bg, fg=fg)
    title.pack(anchor="w")

    sub = tk.Label(frame, text=("Unit passed all tests." if overall_pass else "Issues detected � see details below."),
                   font=("Segoe UI", 14), bg=bg, fg=fg)
    sub.pack(anchor="w", pady=(0,10))

    box_bg = "#0f5f0f" if overall_pass else "#6b1414"
    box = tk.Frame(frame, bg=box_bg)
    box.pack(fill="both", expand=True, pady=(4,12))

    canvas = tk.Canvas(box, bg=box_bg, highlightthickness=0)
    vsb = ttk.Scrollbar(box, orient="vertical", command=canvas.yview)
    inner = tk.Frame(canvas, bg=box_bg)
    inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
    canvas.create_window((0,0), window=inner, anchor="nw")
    canvas.configure(yscrollcommand=vsb.set)
    canvas.pack(side="left", fill="both", expand=True)
    vsb.pack(side="right", fill="y")

    if overall_pass:
        tk.Label(inner, text="Ready for next unit.", bg=box_bg, fg="white", font=("Segoe UI", 12)).pack(anchor="w", pady=4, padx=6)
    else:
        if not failures:
            tk.Label(inner, text="Failure detected (no details captured).", bg=box_bg, fg="white", font=("Segoe UI", 12)).pack(anchor="w", pady=4, padx=6)
        else:
            for msg in failures:
                tk.Label(inner, text="� " + msg, bg=box_bg, fg="white", font=("Segoe UI", 12), justify="left", wraplength=650)\
                  .pack(anchor="w", pady=2, padx=6)

    btns = tk.Frame(frame, bg=bg)
    btns.pack(fill="x", pady=(8,0))

    result = {"action": "next"}

    def do_next(event=None):
        result["action"] = "next"
        root.destroy()
    def do_quit():
        result["action"] = "quit"
        root.destroy()

    next_btn = tk.Button(btns, text="Test Next Unit (Enter)", command=do_next, font=("Segoe UI", 12), bg="white")
    quit_btn = tk.Button(btns, text="Quit", command=do_quit, font=("Segoe UI", 12))
    next_btn.pack(side="left", padx=(0,8))
    quit_btn.pack(side="left")

    root.bind("<Return>", do_next)
    root.mainloop()
    return result["action"]

# ------------- MAIN -------------
def main():
    print("=== AL5887 + OPT4060 Production Tester (flasherx2_RevD_Prod) ===")

    al5887_init(BUS_LED, ADDR_LED, global_dim=0x20)

    prepared = []
    for addr, pair, header in SENSORS:
        busno = sns_find_and_init(addr)
        prepared.append({"addr": addr, "pair": pair, "header": header, "bus": busno})

    with SMBus(BUS_LED) as bled:
        if BAKED_MAP:
            chmap_by_addr = {s["addr"]: BAKED_MAP[s["addr"]] for s in prepared}
        else:
            print("No BAKED_MAP provided � learning channel map once...")
            chmap_by_addr = learn_channel_map_quick(bled, prepared)
            print("Use these in future to avoid pre-test light:", {hex(k): v for k,v in chmap_by_addr.items()})

    while True:
        overall, failures = single_run(prepared, chmap_by_addr)
        action = show_result_popup(overall, failures)
        if action == "quit":
            break

if __name__ == "__main__":
    main()