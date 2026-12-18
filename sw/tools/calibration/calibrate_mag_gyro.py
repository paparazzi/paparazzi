#!/usr/bin/env python3
#
# Copyright (C) 2026 Ewoud Smeur
#
# This file is part of paparazzi.
#
# paparazzi is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2, or (at your option)
# any later version.
#
# paparazzi is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with paparazzi; see the file COPYING.  If not, see
# <http://www.gnu.org/licenses/>.

'''
Gyro-aided magnetometer calibration from a flight log (see mag_gyro_calib.py).

No calibration dance is needed: a normal flight (turns and some roll/pitch) or turning the
vehicle by hand about two axes is enough. The calibration of the IMU module is estimated:
neutral, scale_f, the battery current compensation (current_scale) and the rotation of the
magnetometer (body_to_sensor_f), with the gyro bias. The field strength for ins_ekf2 comes from
the world magnetic model at the position of the flight.

Log: a .data file with
  - the gyro: IMU_GYRO_SCALED (or IMU_GYRO), in the body frame
  - the magnetometer: IMU_MAG_RAW or IMU_MAG_CURRENT_CALIBRATION (raw), else IMU_MAG_SCALED or
    IMU_MAG (then the raw values are rebuilt with the calibration of the flight)
  - the battery current: IMU_MAG_CURRENT_CALIBRATION or ENERGY, for the current compensation
  - optional: GPS_INT (strength, height), ROTORCRAFT_FP (height, attitude) or ATTITUDE (attitude for --check)
The airframe of the flight is needed (body_to_imu, the axis signs and the calibration of the flight): the
.log next to the .data (the configuration of the flight) or --airframe.

The result is checked (rotation about two axes, determined parameters, plausible values): when a check
fails, no XML is written, unless --force.
'''

import argparse
import os
import sys
import numpy as np

import mag_gyro_calib as mgc


def fmt_vect(v, f="{:.4f}"):
    return "{ " + ", ".join(f.format(x) for x in v) + " }"


def format_mag_struct(abi_id, neutral, scale_f, current_scale=None, imu_to_sensor=None, strength=None,
                      location="", indent="  "):
    """IMU_MAG_CALIB struct of the airframe file (strength 0: unknown)."""
    i = indent
    s = f'{i}<field type="struct">\n'
    s += f'{i}  <field name="abi_id" value="{abi_id}"/>\n'
    s += f'{i}  <field name="calibrated" type="struct">\n'
    s += f'{i}    <field name="neutral" value="true"/>\n'
    s += f'{i}    <field name="scale_f" value="true"/>\n'
    if current_scale is not None:
        s += f'{i}    <field name="current" value="true"/>\n'
    if imu_to_sensor is not None:
        s += f'{i}    <field name="rot_euler" value="true"/>\n'
    s += f'{i}  </field>\n'
    s += f'{i}  <field name="neutral" value="{",".join(str(int(round(x))) for x in neutral)}" type="int[]"/>\n'
    s += f'{i}  <field name="scale_f" value="{fmt_vect(scale_f)}"/>\n'
    if current_scale is not None:
        s += f'{i}  <!-- raw units per A of the battery current -->\n'
        s += f'{i}  <field name="current_scale" value="{fmt_vect(current_scale)}"/>\n'
    if imu_to_sensor is not None:
        s += f'{i}  <!-- imu to magnetometer eulers (rad): {fmt_vect(np.degrees(imu_to_sensor), "{:.2f}")} deg -->\n'
        s += f'{i}  <field name="body_to_sensor_f" value="{fmt_vect(imu_to_sensor)}"/>\n'
    if strength is not None:
        if strength > 0.:
            s += f'{i}  <!-- WMM field strength where it was calibrated: {location} -->\n'
            s += f'{i}  <field name="strength" value="{strength:.4f}"/>\n'
        else:
            s += f'{i}  <!-- field strength where it was calibrated unknown (no position): ins_ekf2 uses the WMM '\
                 f'at the flight plan origin -->\n'
            s += f'{i}  <field name="strength" value="0"/>\n'
    s += f'{i}</field>\n'
    return s


def stats(e):
    e = np.degrees(e)
    return (f"rms {np.sqrt(np.mean(e ** 2)):5.2f} deg, mean {e.mean():6.2f} deg, "
            f"5..95% {np.percentile(e, 5):6.1f}..{np.percentile(e, 95):5.1f} deg")


def rot_angle(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1.) / 2., -1., 1.)))


def find_airframe(args):
    """Airframe of the flight: --airframe, else the .log next to the .data (None if none)."""
    if args.airframe is not None:
        return args.airframe
    log_conf = os.path.splitext(args.log)[0] + ".log"
    return log_conf if os.path.isfile(log_conf) else None


def legacy_comments(cal):
    """What to remove from the airframe: the legacy IMU_MAG_<axis>_NEUTRAL/_SENS defines replace IMU_MAG_CALIB
    in imu.c, IMU_MAG_<axis>_SIGN gives a warning with it."""
    if not cal["legacy"]:
        return []
    names = ", ".join(cal["legacy"])
    return [f"remove the defines {names} from the airframe (MAG_... in the IMU section): they replace (or conflict "
            "with) IMU_MAG_CALIB"]


def output_xml(airframe, ac_id, mag_id, cal, struct_of, notes=()):
    """IMU_MAG_CALIB define with the new struct (struct_of(abi_id)), merged with the other magnetometers of the
    airframe; the struct of the flight calibration is replaced (keeping its symbolic abi_id)."""
    import calibration_utils
    old_structs = calibration_utils.airframe_calib_structs(airframe, "MAG", ac_id=ac_id) if airframe else []
    ids = mgc.abi_sender_ids()
    key = None
    if cal is not None and cal.get("abi_id") is not None:
        key = cal["abi_id"]
    else:
        for a, _ in old_structs:
            if a == str(mag_id) or ids.get(a) == mag_id:
                key = a
    if key is None:
        key = str(mag_id)
    struct = struct_of(str(mag_id) if key == "ABI_BROADCAST" else key)
    notes = list(notes)
    if old_structs:
        structs, kept = calibration_utils.merge_calib_structs(old_structs, {key: struct})
        notes += [f"magnetometer {k} not calibrated now, kept from the airframe" for k in kept]
        return calibration_utils.format_xml_define("MAG", structs, notes)
    return calibration_utils.format_xml_define("MAG", [struct], notes)


def onboard(args):
    """Airframe calibration from the estimate of the mag_calib_gyro module in a log."""
    msgs, ac = mgc.read_log_messages(args.log, ["MAG_CALIB_GYRO", "GPS_INT"], args.ac_id)
    if "MAG_CALIB_GYRO" not in msgs:
        print("Error: no MAG_CALIB_GYRO messages in the log")
        sys.exit(1)
    status_names = {"OFF": 0, "WAITING": 1, "RUNNING": 2, "CONVERGED": 3}
    last = None
    for t, row in zip(*msgs["MAG_CALIB_GYRO"]):
        f = row.decode().split()
        if len(f) < 12:
            continue
        # mag_id status updates [rejected] neutral scale_f current_scale eulers gyro_bias std_offset std_rot
        # std_scale residual (rejected since the first version)
        k = 1 if len(f) >= 13 else 0
        mag_id = int(f[0])
        status = status_names.get(f[1], None) if not f[1].isdigit() else int(f[1])
        if (args.mag_id is not None and mag_id != args.mag_id) or status not in (2, 3):
            continue
        vec = [np.array([float(x) for x in v.split(",")]) for v in f[3 + k:8 + k]]
        last = dict(t=t, mag_id=mag_id, status=status, updates=int(f[2]), rejected=int(f[3]) if k else None,
                    neutral=vec[0], scale_f=vec[1], current_scale=vec[2], eulers=vec[3], gyro_bias=vec[4],
                    std_offset=float(f[8 + k]), std_rot=float(f[9 + k]), std_scale=float(f[10 + k]),
                    residual=float(f[11 + k]))
    if last is None:
        print("Error: the module never ran in this log (status RUNNING or CONVERGED)")
        sys.exit(1)
    e = last
    print(f"Aircraft {ac}, magnetometer {e['mag_id']}: estimate at {e['t']:.1f} s, "
          f"{'converged' if e['status'] == 3 else 'not converged'}, {e['updates']} updates"
          + (f", {e['rejected']} rejected" if e["rejected"] is not None else ""))
    print(f"1-sigma: offset {e['std_offset'] * 100:.2f} % of the field, rotation {np.degrees(e['std_rot']):.2f} deg, "
          f"scale {e['std_scale'] * 100:.2f} %; residual {e['residual']:.4f}; gyro bias "
          f"{fmt_vect(np.degrees(e['gyro_bias']), '{:.3f}')} deg/s")
    strength, location = 0., ""
    if args.lat is not None and args.lon is not None:
        strength, location = mgc.wmm_lookup(args.lat, args.lon, "totalintensity"), f"{args.lat:.4f} {args.lon:.4f} (given)"
    elif "GPS_INT" in msgs:
        t, rows = msgs["GPS_INT"]
        g = mgc.numeric_fields(rows, 16)
        g = g[(g[:, 15] >= 3) & np.isfinite(g[:, 3])]
        if len(g):
            lat, lon = np.median(g[:, 3]) * 1e-7, np.median(g[:, 4]) * 1e-7
            strength, location = mgc.wmm_lookup(lat, lon, "totalintensity"), f"{lat:.4f} {lon:.4f} (GNSS in the log)"
    if not strength:
        print("Warning: no GNSS fix in the log, strength 0 (unknown) written (use --lat and --lon)")
    airframe, cal, notes = find_airframe(args), None, []
    if airframe is not None:
        try:
            cal = mgc.read_airframe_mag_calib(airframe, e["mag_id"], ac)
            notes = legacy_comments(cal)
        except (ValueError, OSError) as err:
            print(f"Error: can't read the airframe {airframe}: {err}")
            sys.exit(1)
    else:
        print("No airframe (no .log next to the .data, no --airframe): not merged with the other magnetometers")
    for n in notes:
        print("Warning: " + n)
    print()
    print(output_xml(airframe, ac, e["mag_id"], cal,
                     lambda abi: format_mag_struct(abi, e["neutral"], e["scale_f"], e["current_scale"], e["eulers"],
                                                   strength, location), notes))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", help="log file (.data)")
    parser.add_argument("-i", "--id", dest="ac_id", help="aircraft id (default: the one with the most messages)")
    parser.add_argument("--mag-id", type=int, help="ABI id of the magnetometer (default: the one with the most samples)")
    parser.add_argument("--gyro-id", type=int, help="ABI id of the gyro (default: the one with the most samples)")
    parser.add_argument("-a", "--airframe", help="airframe of the flight (default: the .log next to the .data): "
                        "calibration of the flight, merged in the result")
    parser.add_argument("--start", type=float, help="start time (s in the log)")
    parser.add_argument("--end", type=float, help="end time (s in the log)")
    parser.add_argument("--min-height", type=float, default=5., help="only samples above this height above the "
                        "ground (m, default 5, the field is often disturbed near the takeoff spot), 0: all")
    parser.add_argument("--rate", type=float, default=20., help="sample rate of the fit (Hz, default 20)")
    parser.add_argument("--window", type=float, default=20., help="length of the gyro integration windows (s, default 20)")
    parser.add_argument("--norm-gate", type=float, default=0.1, help="reject samples with a field norm more than "
                        "this off (fraction, default 0.1)")
    parser.add_argument("--no-current", action="store_true", help="no fit of the battery current compensation "
                        "(the one of the flight calibration is kept)")
    parser.add_argument("--no-rotation", action="store_true", help="keep the rotation of the flight calibration "
                        "(for little motion about the roll and pitch axes)")
    parser.add_argument("--imu-to-mag", help="phi,theta,psi (deg): rotation set by the driver when the "
                        "calibration of the flight has none")
    parser.add_argument("--lat", type=float, help="latitude for the field strength (deg, default: GNSS in the log)")
    parser.add_argument("--lon", type=float, help="longitude for the field strength (deg, default: GNSS in the log)")
    parser.add_argument("--check", action="store_true", help="compare the magnetic heading with the heading of the "
                        "estimator, old and new calibration (only meaningful if the estimator heading doesn't come "
                        "from this magnetometer, e.g. dual GNSS heading)")
    parser.add_argument("--att-order", choices=["ZYX", "ZXY"], help="order of the eulers of ROTORCRAFT_FP for --check "
                        "(default: ZXY with guidance_indi_hybrid in the airframe, else ZYX; ATTITUDE is ZYX)")
    parser.add_argument("--force", action="store_true", help="write the XML even when the checks of the result fail")
    parser.add_argument("--onboard", action="store_true", help="no fit: airframe calibration from the last estimate "
                        "of the mag_calib_gyro module in the log (MAG_CALIB_GYRO messages)")
    parser.add_argument("-p", "--plot", action="store_true", help="plot the field norm and heading errors")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args()

    if not os.path.isfile(args.log):
        parser.error(f"{args.log} not found")
    print(f"Reading {args.log}")
    if args.onboard:
        onboard(args)
        return
    try:
        d = mgc.load_log(args.log, args.ac_id, args.gyro_id, args.mag_id)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)
    mag_id = d["mag_id"]
    print(f"Aircraft {d['ac_id']}: gyro {d['gyro_id']} ({len(d['gyro_t'])} samples, ids {d['gyro_ids']}), "
          f"magnetometer {mag_id} ({d['mag_msg']}, {len(d['mag_t'])} samples, ids {d['mag_ids']})")
    scaled = d["mag_kind"] == "scaled"

    # calibration of the flight
    airframe = find_airframe(args)
    if airframe is None:
        print("Error: the airframe of the flight is needed (body_to_imu, the axis signs and the calibration of the "
              "flight): keep the .log of the flight next to the .data, or give the airframe with -a")
        sys.exit(1)
    try:
        cal = mgc.read_airframe_mag_calib(airframe, mag_id, d["ac_id"], d["mag_ids"])
    except Exception as e:
        print(f"Error: can't read the airframe {airframe}: {e}")
        sys.exit(1)
    if not cal["found"]:
        print(f"No calibration of magnetometer {mag_id} in {airframe}: defaults of the IMU module and of the driver")
    if cal["unknown"]:
        reasons = "; ".join(cal["unknown"])
        if scaled:
            print(f"Error: the calibration of the flight in {airframe} can't be known ({reasons}), so the raw values "
                  f"can't be rebuilt from {d['mag_msg']}: log IMU_MAG_RAW, or fix the airframe")
            sys.exit(1)
        print(f"Warning: the calibration of the flight can't be known ({reasons}): only used as a reference")
    notes = legacy_comments(cal)
    for n in notes:
        print("Warning: " + n)
    i2m_default = np.radians([float(x) for x in args.imu_to_mag.split(",")]) if args.imu_to_mag else None
    if d["att_msg"] == "ROTORCRAFT_FP":
        d["att_order"] = args.att_order or mgc.airframe_att_order(airframe, d["ac_id"])
    rotation_explicit = cal["imu_to_sensor"] is not None or i2m_default is not None \
        or cal["imu_to_sensor_driver"] is not None
    if args.no_rotation and any("rotation" in u for u in cal["unknown"]):
        print("Error: --no-rotation needs the rotation of the flight calibration, which can't be known")
        sys.exit(1)

    # current at the magnetometer samples (none where the log has no current around)
    t = d["mag_t"]
    cur, cur_near = None, np.ones(len(t), dtype=bool)
    if d["cur_t"] is not None and len(d["cur_t"]):
        ct = d["cur_t"]
        cur = np.interp(t, ct, d["cur"])
        j = np.clip(np.searchsorted(ct, t), 1, len(ct) - 1)
        cur_near = np.minimum(np.abs(t - ct[j - 1]), np.abs(ct[j] - t)) <= 2.
    c_ref = cal["current_scale"] if cal["calibrated"].get("current") else np.zeros(3)
    cur_or_0 = cur if cur is not None else np.zeros(len(t))

    R_bs0 = mgc.calib_matrices(cal, i2m_default)
    if scaled:
        if cal["imu_to_sensor"] is None and i2m_default is None and cal["imu_to_sensor_driver"] is None:
            print("Note: no rotation in the calibration of the flight, identity assumed (use --imu-to-mag if the "
                  "driver sets one)")
        # without current in the log, the rebuilt raw values are compensated with the current_scale of the flight
        raw = mgc.raw_of_scaled(d["mag"], cur_or_0, cal, R_bs0)
    else:
        raw = d["mag"]

    idx, info = mgc.select_samples(d, args.start, args.end, args.min_height, args.rate)
    for line in info:
        print(line)
    use_current = cur is not None and not args.no_current
    if cur is not None and (use_current or np.any(c_ref != 0.)):
        far = ~cur_near[idx]
        if np.any(far):
            print(f"{np.count_nonzero(far)} samples without current in the log around them left out")
            idx = idx[~far]
    if len(idx) < 100:
        print(f"Error: only {len(idx)} samples to fit")
        sys.exit(1)
    if use_current and not mgc.current_usable(cur[idx]):
        print(f"Current range {np.ptp(cur[idx]):.1f} A (below 1 A): no current fit")
        use_current = False
    print(f"Fit on {len(idx)} samples from {t[idx[0]]:.1f} to {t[idx[-1]]:.1f} s")

    # current compensation: fitted, else the one of the flight calibration is applied before the fit and kept
    if use_current:
        m_fit = raw
    elif cur is not None:
        m_fit = raw - np.outer(cur, c_ref)
        current_out = c_ref if cal["calibrated"].get("current") else None
        if np.any(c_ref != 0.):
            print(f"current_scale of the flight calibration kept: {fmt_vect(c_ref)}")
    elif scaled:
        m_fit = raw
        current_out = c_ref if cal["calibrated"].get("current") else None
        print("No battery current in the log: the scaled values have the current compensation of the flight, "
              + (f"its current_scale is kept: {fmt_vect(c_ref)}" if np.any(c_ref != 0.) else "none"))
    else:
        m_fit = raw
        current_out = np.zeros(3)
        print("No battery current in the log: current_scale 0 written (the neutral has the mean effect of the "
              "current)")

    # motion: rotations about two axes needed
    errors = []
    exc, axes = mgc.rotation_excitation(d["gyro_t"], d["gyro"], t[idx])
    print(f"Rotation about the second axis {exc[1]:.3f}, the third {exc[2]:.3f} of the first (rms rates; "
          f"error below {mgc.EXCITATION_ERROR:g}, warning below {mgc.EXCITATION_WARN:g})")
    if exc[1] < mgc.EXCITATION_ERROR:
        errors.append(f"rotation about one axis only (body axis {fmt_vect(axes[:, 0], '{:.2f}')}): the calibration "
                      "is undetermined, rotations about another axis are needed (roll and pitch, or turning the "
                      "vehicle by hand about a tilted axis)")
        if not args.force:
            print("Error: " + errors[-1])
            print("No calibration written (--force to fit anyway)")
            sys.exit(1)
    elif exc[1] < mgc.EXCITATION_WARN:
        print("Warning: little rotation about a second axis, the calibration may be poorly determined "
              "(larger bank angles in the turns would help)")

    A_ref = R_bs0.T * cal["scale"]
    sign_ref = cal["scale"]
    Q_fixed = R_bs0.T
    try:
        res = mgc.calibrate(m_fit[idx], cur[idx] if use_current else None, d["gyro_t"], d["gyro"], t[idx],
                            window=args.window, current=use_current, rotation=not args.no_rotation,
                            norm_gate=args.norm_gate, sign_ref=sign_ref, A_ref=A_ref, Q_fixed=Q_fixed,
                            verbose=args.verbose)
    except (ValueError, np.linalg.LinAlgError) as e:
        print(f"Error: fit failed: {e}")
        sys.exit(1)
    used = idx[res["used"]]
    print(f"{len(used)} samples used in {res['windows']} windows, residual rms {res['residual']:.4f} "
          f"(unit field), gyro bias {fmt_vect(np.degrees(res['gyro_bias']), '{:.3f}')} deg/s")
    if not res["converged"]:
        print(f"Warning: the last refinement stopped at its limit ({res['nfev']} evaluations), not converged")
    if use_current:
        current_out = res["current_scale"]

    # airframe values
    R_bs = res["Q"].T
    R_bi = mgc.dcm_of_eulers(*cal["body_to_imu"])
    imu_to_sensor = mgc.eulers_of_dcm(R_bs @ R_bi.T) if not args.no_rotation else None
    scale_f = res["scale"] * 2. ** mgc.MAG_FRAC

    sig = res["sigma"]
    if sig is not None:
        print("Approximate 1-sigma: neutral " + fmt_vect(sig["neutral"] * 100, "{:.2f}") + " % of the field, scale "
              + fmt_vect(sig["scale"] * 100, "{:.2f}") + " %"
              + (", rotation " + fmt_vect(np.degrees(sig["rotation"]), "{:.2f}") + " deg" if "rotation" in sig else "")
              + (", current " + fmt_vect(sig["current_scale"] * 1e4, "{:.2f}") + " % per 100 A"
                 if "current_scale" in sig else ""))
        weak = [a for i, a in enumerate("xyz") if sig["neutral"][i] > 0.01 or sig["scale"][i] > 0.01]
        weak_rot = "rotation" in sig and np.degrees(np.max(sig["rotation"])) > 0.5
        if weak or weak_rot:
            print("Warning: poorly determined: " + ", ".join([f"sensor {a} axis" for a in weak] + (["rotation"] if weak_rot else []))
                  + ". More rotation about the roll and pitch axes would help (larger bank angles in the turns)"
                  + ("; --no-rotation keeps the rotation of the flight" if weak_rot else ""))
    if use_current:
        k_body = (res["current_scale"] * res["scale"]) @ R_bs
        print(f"Current effect: {fmt_vect(k_body * 100 * 100, '{:.1f}')} % of the field per 100 A (body frame), "
              f"current {np.min(cur[used]):.0f} to {np.max(cur[used]):.0f} A")
    if cal["found"]:
        dn = ((res["neutral"] - cal["neutral"]) * res["scale"]) @ R_bs
        print("Change from the flight calibration: neutral " + fmt_vect(dn * 100, "{:.1f}") + " % of the field, scale "
              + fmt_vect((res["scale"] / cal["scale"] - 1.) * 100, "{:.1f}") + " %, rotation "
              + f"{rot_angle(R_bs @ R_bs0.T):.2f} deg")

    # field strength where it was calibrated
    strength, location = 0., ""
    if args.lat is not None and args.lon is not None:
        lat, lon, src = args.lat, args.lon, "given"
    elif d["gps_t"] is not None and len(d["gps_t"]):
        g = (d["gps_t"] >= t[used[0]]) & (d["gps_t"] <= t[used[-1]])
        g = g if np.any(g) else np.ones(len(d["gps_t"]), dtype=bool)
        lat, lon, src = np.median(d["lat"][g]), np.median(d["lon"][g]), "GNSS in the log"
    else:
        lat = lon = None
    if lat is None:
        print("Warning: no GNSS fix in the log, strength 0 (unknown) written (use --lat and --lon)")
    else:
        strength = mgc.wmm_lookup(lat, lon, "totalintensity")
        location = f"{lat:.4f} {lon:.4f} ({src})"
        print(f"Field strength at {location}: {strength:.4f} gauss")

    # checks of the result
    p_err, p_warn = mgc.plausibility(res, m_fit[used], cal if cal["found"] else None, strength, rotation_explicit,
                                     R_bs0)
    errors += p_err
    for w in p_warn:
        print("Warning: " + w)

    # heading check against the estimator
    new_body = mgc.scaled_of_raw(raw, cur_or_0, res["neutral"], res["scale"],
                                 current_out if current_out is not None else np.zeros(3), R_bs)
    old_body = d["mag"] if scaled else mgc.scaled_of_raw(raw, cur_or_0, cal["neutral"], cal["scale"],
                                                          cal["current_scale"], R_bs0)
    att = decl = None
    if args.check:
        if d["att_t"] is None or lat is None:
            print("No attitude (ROTORCRAFT_FP, ATTITUDE) or position in the log, no heading check")
        else:
            decl = mgc.wmm_lookup(lat, lon, "declination")
            att = mgc.interp_angles(t[idx], d["att_t"], d["att"])
            order = d["att_order"]
            print(f"Magnetic heading - estimator heading on the {len(idx)} fit samples (declination "
                  f"{np.degrees(decl):.2f} deg, {d['att_msg']} {order} eulers):")
            print(f"  flight calibration: {stats(mgc.heading_error(old_body[idx], att, decl, order))}")
            print(f"  new calibration:    {stats(mgc.heading_error(new_body[idx], att, decl, order))}")

    print()
    if errors:
        for e in errors:
            print("Error: " + e)
        if not args.force:
            print("No calibration written: the result can't be right (--force to write it anyway)")
            sys.exit(1)
        notes = [f"WARNING: written with --force, the checks failed: {e}" for e in errors] + notes
    print(output_xml(airframe, d["ac_id"], mag_id, cal,
                     lambda abi: format_mag_struct(abi, res["neutral"], scale_f, current_out, imu_to_sensor,
                                                   strength, location), notes))

    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2 if att is not None else 1, 1, sharex=True, squeeze=False)
        ax[0, 0].plot(t[idx], np.linalg.norm(old_body[idx], axis=1), ".", ms=2, label="flight calibration")
        ax[0, 0].plot(t[idx], np.linalg.norm(new_body[idx], axis=1), ".", ms=2, label="new calibration")
        ax[0, 0].set_ylabel("field norm")
        ax[0, 0].legend()
        if att is not None:
            order = d["att_order"]
            ax[1, 0].plot(t[idx], np.degrees(mgc.heading_error(old_body[idx], att, decl, order)), ".", ms=2,
                          label="flight calibration")
            ax[1, 0].plot(t[idx], np.degrees(mgc.heading_error(new_body[idx], att, decl, order)), ".", ms=2,
                          label="new calibration")
            ax[1, 0].set_ylabel("heading error (deg)")
            ax[1, 0].legend()
        ax[-1, 0].set_xlabel("time (s)")
        plt.show()


if __name__ == "__main__":
    main()
