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
Gyro-aided magnetometer calibration.

The earth magnetic field is constant during a flight, so in the body frame it only turns with
the vehicle, as the gyros measure. Over a window of samples k, with C_k the rotation of the body
since the window start (gyro integration) and f_w the unknown field direction at the window start:

    h_k = Q diag(s) (m_k - n - c I_k) = C_k^T f_w,    |f_w| = 1

with m_k the raw magnetometer (sensor frame), I_k the battery current and the calibration of the
IMU module: neutral n, scale s (scale_f / 2^11), current_scale c, and Q the rotation from the
sensor to the body frame (the transpose of body_to_sensor). Unlike the sphere fit, the motion
doesn't have to cover all orientations: rotations about two axes are enough (e.g. the turns and
the roll/pitch of a normal flight), and the rotation of the magnetometer is estimated too.

The gyro bias is estimated with the calibration (first order in each iteration, then the gyros
are integrated again). The fit starts from a linear solution (homogeneous least squares in
A = Q diag(s), A n, A c and the f_w) and is refined with a robust loss.

Units of the field: 1 is the field where the vehicle flew, so the strength (gauss) for the
airframe comes from the world magnetic model at that position.
'''

import os
import re
import numpy as np
from scipy import optimize, sparse

MAG_FRAC = 11       # INT32_MAG_FRAC
RATE_FRAC = 12      # INT32_RATE_FRAC
ANGLE_FRAC = 12     # INT32_ANGLE_FRAC
POS_FRAC = 8        # INT32_POS_FRAC

PPRZ_HOME = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
ABI_SENDER_IDS = os.path.join(PPRZ_HOME, "sw", "airborne", "modules", "core", "abi_sender_ids.h")


# ------------------------------------------------------------------------------------------------
# Rotations (quaternions w, x, y, z; rotation matrices as numpy arrays, vectors in rows)

def quat_mult(a, b):
    """Hamilton product a * b of quaternion arrays (..., 4)."""
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def quat_of_rotvec(v):
    """Quaternions of rotation vectors (..., 3)."""
    ang = np.linalg.norm(v, axis=-1)
    small = ang < 1e-9
    k = np.where(small, 0.5 - ang ** 2 / 48., np.sin(ang / 2.) / np.where(small, 1., ang))
    return np.concatenate([np.cos(ang / 2.)[..., None], v * k[..., None]], axis=-1)


def rmat_of_quat(q):
    """Rotation matrices R (v_ref = R v_body) of quaternions (..., 4)."""
    w, x, y, z = np.moveaxis(q, -1, 0)
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z); R[..., 0, 1] = 2 * (x * y - w * z); R[..., 0, 2] = 2 * (x * z + w * y)
    R[..., 1, 0] = 2 * (x * y + w * z); R[..., 1, 1] = 1 - 2 * (x * x + z * z); R[..., 1, 2] = 2 * (y * z - w * x)
    R[..., 2, 0] = 2 * (x * z - w * y); R[..., 2, 1] = 2 * (y * z + w * x); R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def rmat_of_rotvec(v):
    return rmat_of_quat(quat_of_rotvec(np.asarray(v, dtype=float)))


def quat_scan(dq):
    """Inclusive product scan: out[i] = dq[0] * dq[1] * ... * dq[i] (in that order)."""
    x = dq.copy()
    d = 1
    while d < len(x):
        x[d:] = quat_mult(x[:-d], x[d:])
        x[d:] /= np.linalg.norm(x[d:], axis=1)[:, None]
        d *= 2
    return x


def dcm_of_eulers(phi, theta, psi):
    """Paparazzi rotation matrix (frame A to B, v_B = R v_A) of the ZYX eulers of B in A
    (float_rmat_of_eulers_321)."""
    sphi, cphi, sthe, cthe, spsi, cpsi = np.sin(phi), np.cos(phi), np.sin(theta), np.cos(theta), np.sin(psi), np.cos(psi)
    return np.array([[cthe * cpsi, cthe * spsi, -sthe],
                     [sphi * sthe * cpsi - cphi * spsi, sphi * sthe * spsi + cphi * cpsi, sphi * cthe],
                     [cphi * sthe * cpsi + sphi * spsi, cphi * sthe * spsi - sphi * cpsi, cphi * cthe]])


def eulers_of_dcm(R):
    """ZYX eulers (phi, theta, psi) of a Paparazzi rotation matrix (float_eulers_of_rmat)."""
    return np.array([np.arctan2(R[1, 2], R[2, 2]), -np.arcsin(np.clip(R[0, 2], -1., 1.)), np.arctan2(R[0, 1], R[0, 0])])


def nearest_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1., 1., np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------------------------------------
# Log reading

def read_log_messages(filename, names, ac_id=None):
    """Messages of a Paparazzi .data log: {name: (times, [field strings])}, for one aircraft.
    Without ac_id, the aircraft with the most messages is used. Returns (messages, ac_id)."""
    wanted = {n.encode() for n in names}
    msgs = {}
    count = {}
    with open(filename, "rb") as f:
        for line in f:
            parts = line.split(None, 3)
            if len(parts) < 3:
                continue
            ac = parts[1]
            count[ac] = count.get(ac, 0) + 1
            if parts[2] in wanted:
                try:
                    t = float(parts[0])
                except ValueError:
                    continue
                msgs.setdefault((ac, parts[2]), []).append((t, parts[3] if len(parts) > 3 else b""))
    if not count:
        return {}, None
    if ac_id is None:
        ac = max(count, key=count.get)
    else:
        ac = str(ac_id).encode()
    out = {}
    for (a, name), rows in msgs.items():
        if a == ac:
            out[name.decode()] = (np.array([r[0] for r in rows]), [r[1] for r in rows])
    return out, ac.decode()


def numeric_fields(rows, ncols):
    """Array (N x ncols) of the first ncols numeric fields of message rows."""
    out = np.full((len(rows), ncols), np.nan)
    for i, r in enumerate(rows):
        v = r.split()
        try:
            out[i] = [float(x) for x in v[:ncols]]
        except ValueError:
            pass
    return out


LOG_MESSAGES = ["IMU_GYRO_SCALED", "IMU_GYRO", "IMU_MAG_RAW", "IMU_MAG_CURRENT_CALIBRATION", "IMU_MAG_SCALED",
                "IMU_MAG", "ENERGY", "GPS_INT", "ROTORCRAFT_FP", "ATTITUDE"]


def _by_id(msgs, name, ncols):
    """{sensor id: (t, values)} of a message with the sensor id first."""
    if name not in msgs:
        return {}
    t, rows = msgs[name]
    v = numeric_fields(rows, ncols)
    ok = np.all(np.isfinite(v), axis=1)
    t, v = t[ok], v[ok]
    return {int(i): (t[v[:, 0] == i], v[v[:, 0] == i, 1:]) for i in np.unique(v[:, 0])}


def load_log(filename, ac_id=None, gyro_id=None, mag_id=None, verbose=False, fp_order="ZYX"):
    """Gyro, magnetometer, current, GNSS and attitude of a log (see LOG_MESSAGES).

    mag_kind is 'raw' (sensor frame, IMU_MAG_RAW / IMU_MAG_CURRENT_CALIBRATION) or 'scaled'
    (body frame after the calibration of the flight, IMU_MAG_SCALED / IMU_MAG), in which case the
    calibration of the flight is needed to get the raw values back (raw_of_scaled).

    The current is the one of IMU_MAG_CURRENT_CALIBRATION (per sample) if that is the magnetometer
    message, else ENERGY. The attitude is ATTITUDE (ZYX eulers) if in the log, else ROTORCRAFT_FP,
    whose eulers are ZXY with guidance_indi_hybrid (fp_order, see airframe_att_order): att_order
    is the order of the eulers in att, for heading_error."""
    msgs, ac = read_log_messages(filename, LOG_MESSAGES, ac_id)
    d = {"ac_id": ac}

    gyros = {i: (t, v * 2. ** -RATE_FRAC) for i, (t, v) in _by_id(msgs, "IMU_GYRO_SCALED", 4).items()}
    if not gyros:
        gyros = _by_id(msgs, "IMU_GYRO", 4)
    if not gyros:
        raise ValueError("no IMU_GYRO_SCALED or IMU_GYRO messages in the log")
    if gyro_id is None:
        gyro_id = max(gyros, key=lambda i: len(gyros[i][0]))
    elif gyro_id not in gyros:
        raise ValueError(f"no gyro with id {gyro_id} in the log (ids {sorted(gyros)})")
    d["gyro_id"], d["gyro_ids"] = gyro_id, sorted(gyros)
    d["gyro_t"], d["gyro"] = gyros[gyro_id]

    mags = {}
    for name, kind, ncols, scale in [("IMU_MAG_CURRENT_CALIBRATION", "raw", 5, 1.), ("IMU_MAG_RAW", "raw", 4, 1.),
                                     ("IMU_MAG_SCALED", "scaled", 4, 2. ** -MAG_FRAC), ("IMU_MAG", "scaled", 4, 1.)]:
        for i, (t, v) in _by_id(msgs, name, ncols).items():
            mags.setdefault(i, []).append((name, kind, t, v[:, :3] * scale, v[:, 3] if ncols == 5 else None))
    if not mags:
        raise ValueError("no magnetometer messages in the log (IMU_MAG_RAW, IMU_MAG_SCALED, ...)")
    if mag_id is None:
        mag_id = max(mags, key=lambda i: max(len(m[2]) for m in mags[i]))
    elif mag_id not in mags:
        raise ValueError(f"no magnetometer with id {mag_id} in the log (ids {sorted(mags)})")
    d["mag_id"], d["mag_ids"] = mag_id, sorted(mags)
    # raw values preferred, then the message with the most samples
    name, kind, t, v, cur = max(mags[mag_id], key=lambda m: (m[1] == "raw", len(m[2])))
    d["mag_msg"], d["mag_kind"], d["mag_t"], d["mag"] = name, kind, t, v

    if cur is not None and np.all(np.isfinite(cur)):
        d["cur_t"], d["cur"], d["cur_msg"] = t, cur, name
    elif "ENERGY" in msgs:
        t, rows = msgs["ENERGY"]
        e = numeric_fields(rows, 3)
        ok = np.isfinite(e[:, 2])
        d["cur_t"], d["cur"], d["cur_msg"] = t[ok], e[ok, 2], "ENERGY"
    else:
        d["cur_t"], d["cur"], d["cur_msg"] = None, None, None

    if "GPS_INT" in msgs:
        t, rows = msgs["GPS_INT"]
        g = numeric_fields(rows, 16)
        ok = (g[:, 15] >= 3) & np.isfinite(g[:, 3])
        d["gps_t"], d["lat"], d["lon"], d["hmsl"] = t[ok], g[ok, 3] * 1e-7, g[ok, 4] * 1e-7, g[ok, 6] * 1e-3
    else:
        d["gps_t"] = None

    d["att_t"], d["up_t"], d["att_msg"], d["att_order"] = None, None, None, None
    if "ROTORCRAFT_FP" in msgs:
        t, rows = msgs["ROTORCRAFT_FP"]
        fp = numeric_fields(rows, 9)
        ok = np.all(np.isfinite(fp), axis=1)
        d["att_t"], d["att"], d["att_msg"], d["att_order"] = t[ok], fp[ok, 6:9] * 2. ** -ANGLE_FRAC, "ROTORCRAFT_FP", fp_order
        d["up_t"], d["up"] = t[ok], fp[ok, 2] * 2. ** -POS_FRAC
    if "ATTITUDE" in msgs:
        t, rows = msgs["ATTITUDE"]
        a = numeric_fields(rows, 3)
        ok = np.all(np.isfinite(a), axis=1)
        if np.any(ok):
            # phi, psi, theta in the message, ZYX (stateGetNedToBodyEulers_f)
            d["att_t"], d["att"], d["att_msg"], d["att_order"] = t[ok], a[ok][:, [0, 2, 1]], "ATTITUDE", "ZYX"
    return d


# ------------------------------------------------------------------------------------------------
# Calibration of the airframe (airframe file or the configuration in a .log file)

def abi_sender_ids(header=ABI_SENDER_IDS):
    ids = {}
    try:
        with open(header) as f:
            for m in re.finditer(r"#define\s+(\w+)\s+(\d+)\b", f.read()):
                ids[m.group(1)] = int(m.group(2))
    except OSError:
        pass
    return ids


def _floats(text):
    """Numbers of a field value ('1,2,3', '{ 1., 2., 3. }', 'RadOfDeg(30)', ...)."""
    out = []
    for item in re.sub(r"[{}]", " ", text).split(","):
        item = item.strip()
        m = re.fullmatch(r"RadOfDeg\(\s*(.+?)\s*\)", item)
        out.append(np.radians(float(m.group(1))) if m else float(item))
    return out


def _define_value(el):
    """Number of an airframe define, in rad for an angle in deg (as the airframe generator)."""
    v = _floats(el.get("value", ""))[0]
    if el.get("unit", "") in ("deg", "degree", "degrees"):
        v = np.radians(v)
    return v


def airframe_element(path, ac_id=None):
    """The airframe element of an airframe file or of the configuration in a .log file (with several
    aircraft, the one with ac_id)."""
    import calibration_utils
    return calibration_utils.airframe_element(path, ac_id)


# Magnetometer drivers that set a default calibration (imu_set_defaults_mag): ABI sender id name ->
# (what, detail). Used where the airframe calibration doesn't set it.
MAG_DRIVER_DEFAULTS = {
    "MAG_IST8310_SENDER_ID": ("rotation", "IST8310_MAG_TO_IMU_"),     # imu to sensor eulers of the airframe
    "MAG_LIS3MDL_SENDER_ID": ("rotation", "LIS3MDL_MAG_TO_IMU_"),
    "MAG_UAVCAN_SENDER_ID": None,                                     # identity and scale 1: the IMU defaults
    "IMU_NPS_ID": ("unknown", "neutral and scale_f of the NPS sensor parameters"),
}

MAG_LEGACY = re.compile(r"IMU_MAG_[XYZ]_(NEUTRAL|SENS|SIGN)")


def read_airframe_mag_calib(path, mag_id, ac_id=None, mag_ids=None):
    """Calibration the IMU module applied to the magnetometer mag_id, from an airframe (or the
    configuration in a .log, aircraft ac_id; mag_ids: the magnetometers of the log), as imu.c sets it:
    the IMU_MAG_CALIB structs or the legacy IMU_MAG_<axis>_NEUTRAL/_SENS defines (which replace
    IMU_MAG_CALIB), then the defaults of the IMU module and of the driver. Dict with
      found: a calibration of the airframe applies to mag_id (struct or legacy defines)
      abi_id: the abi_id of that struct as written ('5', 'MAG_RM3100_SENDER_ID', 'ABI_BROADCAST'),
          None for the legacy defines or none
      neutral, scale (float, scale_f / 2^11), current_scale, calibrated (flags as set)
      imu_to_sensor: eulers of rot_euler, None if not set; imu_to_sensor_driver: the default rotation
          of the driver, None if none (identity)
      body_to_imu (eulers), strength (gauss, if set)
      unknown: why the calibration can't be known (empty if known)
      legacy: the legacy defines in the airframe (they replace IMU_MAG_CALIB, so they must be removed
          when writing a new one)"""
    import calibration_utils
    af = airframe_element(path, ac_id)
    defines = calibration_utils.airframe_defines(af)
    defs = {n: el for n, el in defines}
    ids = abi_sender_ids()
    for n, el in defines:
        if n in ids and re.fullmatch(r"\s*\d+\s*", el.get("value", "")):
            ids[n] = int(el.get("value"))
    cal = {"found": False, "abi_id": None, "neutral": np.zeros(3), "scale": np.ones(3) * 2. ** -MAG_FRAC,
           "current_scale": np.zeros(3), "calibrated": {}, "imu_to_sensor": None, "imu_to_sensor_driver": None,
           "body_to_imu": np.zeros(3), "unknown": [], "legacy": [n for n, _ in defines if MAG_LEGACY.fullmatch(n)]}
    unknown = cal["unknown"]

    def number(name, default=None):
        if name not in defs:
            return default
        try:
            return _define_value(defs[name])
        except ValueError:
            unknown.append(f"{name} is not a number ({defs[name].get('value')})")
            return default

    cal["body_to_imu"] = np.array([number(f"IMU_BODY_TO_IMU_{a}", 0.) for a in ("PHI", "THETA", "PSI")])
    sign = np.array([number(f"IMU_MAG_{a}_SIGN", 1.) for a in "XYZ"])

    # calibration entries as IMU_MAG_CALIB (imu.c): (abi_id as written, {field: value text}, element)
    entries = []
    legacy_n = [f"IMU_MAG_{a}_NEUTRAL" for a in "XYZ"]
    legacy_s = [f"IMU_MAG_{a}_SENS" for a in "XYZ"]
    if any(n in defs for n in legacy_n + legacy_s):
        flags = {}
        values = {}
        if any(n in defs for n in legacy_n):
            flags["neutral"] = True
            values["neutral"] = [number(n, np.nan) for n in legacy_n]
        if any(n in defs for n in legacy_s):
            flags["scale"] = True
            values["scale_legacy"] = [number(n, np.nan) for n in legacy_s]
        entries.append(("ABI_BROADCAST", flags, values, None))
    elif "IMU_MAG_CALIB" in defs:
        d = defs["IMU_MAG_CALIB"]
        structs = d.findall("field")
        if not structs and d.get("value", "").strip() not in ("", "{}"):
            unknown.append("IMU_MAG_CALIB is a C initializer (value=\"...\"), not read: write it with <field> elements")
        for struct in structs:
            fields = {f.get("name"): f for f in struct.findall("field")}
            if "abi_id" not in fields:
                continue
            flags = {f.get("name"): f.get("value", "").strip().lower() in ("true", "1")
                     for f in fields["calibrated"].findall("field")} if "calibrated" in fields else {}
            entries.append((fields["abi_id"].get("value", "").strip(), flags, fields, struct))

    def abi_number(a):
        if re.fullmatch(r"-?\d+", a):
            return int(a)
        return ids.get(a)

    match = [e for e in entries if abi_number(e[0]) == mag_id]
    if not match:
        broadcast = [e for e in entries if e[0] == "ABI_BROADCAST"]
        unresolved = [e[0] for e in entries if e[0] != "ABI_BROADCAST" and abi_number(e[0]) is None]
        if broadcast:
            if mag_ids is not None and len(mag_ids) > 1:
                unknown.append("the calibration with abi_id ABI_BROADCAST (or the legacy IMU_MAG_<axis> defines) "
                               "goes to the magnetometer that starts first, unknown with several magnetometers "
                               f"(ids {sorted(mag_ids)})")
            else:
                match = broadcast
        if not match and unresolved:
            unknown.append(f"abi_id {', '.join(unresolved)} unknown (not a number or in abi_sender_ids.h)")
    if match:
        abi, flags, fields, struct = match[0]
        cal["found"], cal["abi_id"], cal["calibrated"] = True, (abi if struct is not None else None), dict(flags)

        def vect(name, n=3):
            f = fields.get(name)
            if f is None:
                unknown.append(f"calibrated.{name} without the {name} field")
                return None
            if isinstance(f, list):
                v = f
            else:
                try:
                    v = _floats(f.get("value", ""))
                except ValueError:
                    unknown.append(f"{name} is not a list of numbers ({f.get('value')})")
                    return None
            if len(v) != n or not np.all(np.isfinite(v)):
                unknown.append(f"{name} is not {n} numbers")
                return None
            return np.array(v, dtype=float)

        if struct is None:   # legacy defines: IMU_MAG_CALIB of imu.c
            if flags.get("neutral"):
                v = vect("neutral")
                if v is not None:
                    cal["neutral"] = v
            if flags.get("scale"):
                v = vect("scale_legacy")
                if v is not None:
                    cal["scale"] = sign * v * 2. ** -MAG_FRAC
                    cal["calibrated"]["scale_f"] = True
        else:
            if flags.get("neutral"):
                v = vect("neutral")
                if v is not None:
                    cal["neutral"] = v
            if flags.get("scale_f"):
                v = vect("scale_f")
                if v is not None:
                    cal["scale"] = v * 2. ** -MAG_FRAC
            elif flags.get("scale"):
                v = vect("scale", 6)
                if v is not None:
                    cal["scale"] = v[:3] / v[3:] * 2. ** -MAG_FRAC
                    cal["calibrated"]["scale_f"] = True
            if flags.get("current"):
                v = vect("current_scale")
                if v is not None:
                    cal["current_scale"] = v
            if flags.get("rotation"):
                unknown.append("the rotation is a matrix (calibrated.rotation), not read")
            elif flags.get("rot_euler"):
                v = vect("body_to_sensor_f")
                if v is not None:
                    cal["imu_to_sensor"] = v
            if "strength" in fields:
                try:
                    cal["strength"] = float(fields["strength"].get("value"))
                except ValueError:
                    pass
            positional = [f.get("value", "") for f in struct.findall("field") if f.get("name") is None]
            if positional:
                unknown.append(f"unnamed field {', '.join(positional)}, not read")

    # defaults of the IMU module and of the driver where the calibration doesn't set them
    driver = next((MAG_DRIVER_DEFAULTS[n] for n in MAG_DRIVER_DEFAULTS if ids.get(n) == mag_id), None)
    fl = cal["calibrated"]
    if driver is not None and driver[0] == "unknown" and not (fl.get("neutral") and fl.get("scale_f")):
        unknown.append(f"default calibration of the driver: {driver[1]}")
    if not fl.get("scale_f"):
        cal["scale"] = sign * 2. ** -MAG_FRAC
    if driver is not None and driver[0] == "rotation" and not (fl.get("rotation") or fl.get("rot_euler")):
        names = [driver[1] + a for a in ("PHI", "THETA", "PSI")]
        if all(n in defs for n in names):
            cal["imu_to_sensor_driver"] = np.array([number(n, 0.) for n in names])
    return cal


def airframe_att_order(path, ac_id=None):
    """Order of the eulers of ROTORCRAFT_FP: 'ZXY' with guidance_indi_hybrid (autopilot_firmware.c),
    else 'ZYX'."""
    af = airframe_element(path, ac_id)
    for m in af.iter("module"):
        name = m.get("name", "") + ("_" + m.get("type") if m.get("type") else "")
        if name.startswith("guidance_indi_hybrid"):
            return "ZXY"
        # module file: GUIDANCE_INDI_HYBRID defined, or depends on guidance_indi_hybrid
        mod = os.path.join(PPRZ_HOME, "conf", "modules", name + ".xml")
        try:
            with open(mod) as f:
                text = f.read()
        except OSError:
            continue
        if re.search(r'<define\s+name="GUIDANCE_INDI_HYBRID"\s+value="(TRUE|1)"', text) or \
                re.search(r"<depends>[^<]*\bguidance_indi_hybrid\b", text):
            return "ZXY"
    return "ZYX"


def calib_matrices(cal, imu_to_sensor_default=None):
    """Rotation body to sensor (Paparazzi matrix) of an airframe calibration, as the IMU module
    composes it: imu_to_sensor * body_to_imu, with imu_to_sensor the one of the calibration (rot_euler),
    else imu_to_sensor_default (given), else the default of the driver, else identity."""
    i2s = cal["imu_to_sensor"]
    if i2s is None:
        i2s = imu_to_sensor_default
    if i2s is None:
        i2s = cal.get("imu_to_sensor_driver")
    if i2s is None:
        i2s = np.zeros(3)
    return dcm_of_eulers(*i2s) @ dcm_of_eulers(*cal["body_to_imu"])


def raw_of_scaled(m_body, cur, cal, body_to_sensor):
    """Raw values (sensor frame) of scaled body frame values (unit field), inverse of imu_mag_raw_cb."""
    return cal["neutral"] + np.outer(cur, cal["current_scale"]) + (m_body @ body_to_sensor.T) / cal["scale"]


def scaled_of_raw(m_raw, cur, neutral, scale, current_scale, body_to_sensor):
    """Scaled body frame values (unit field) of raw values, as imu_mag_raw_cb."""
    return ((m_raw - neutral - np.outer(cur, current_scale)) * scale) @ body_to_sensor


# ------------------------------------------------------------------------------------------------
# WMM table of the PX4 EKF2 (the reference of ins_ekf2)

WMM_TABLE = os.path.join(PPRZ_HOME, "sw", "ext", "px4_ekf2", "lib", "world_magnetic_model", "geo_magnetic_tables.hpp")


def wmm_lookup(lat, lon, what, table_file=WMM_TABLE):
    """'declination' (rad), 'inclination' (rad) or 'totalintensity' (gauss) at lat/lon (deg),
    interpolated in the world magnetic model table of the PX4 EKF2, as ins_ekf2."""
    with open(table_file) as f:
        src = f.read()
    res = float(re.search(r"SAMPLING_RES\s*=\s*([0-9.]+)", src).group(1))
    min_lat = float(re.search(r"SAMPLING_MIN_LAT\s*=\s*(-?[0-9.]+)", src).group(1))
    max_lat = float(re.search(r"SAMPLING_MAX_LAT\s*=\s*(-?[0-9.]+)", src).group(1))
    min_lon = float(re.search(r"SAMPLING_MIN_LON\s*=\s*(-?[0-9.]+)", src).group(1))
    max_lon = float(re.search(r"SAMPLING_MAX_LON\s*=\s*(-?[0-9.]+)", src).group(1))
    scale_name = {"declination": "WMM_DECLINATION_SCALE_TO_DEGREES", "inclination": "WMM_INCLINATION_SCALE_TO_DEGREES",
                  "totalintensity": "WMM_TOTALINTENSITY_SCALE_TO_NANOTESLA"}[what]
    scale = float(re.search(scale_name + r"\s*=\s*([0-9.]+)", src).group(1))
    body = re.search(what + r"_table\[\d+\]\[\d+\]\s*\{(.*?)\n\};", src, re.S).group(1)
    rows = [[int(v) for v in re.findall(r"-?\d+", r.split("*/", 1)[1].split("}")[0])]
            for r in body.split("\n") if "LAT:" in r]
    table = np.array(rows, dtype=float)
    lat = min(max(lat, min_lat), max_lat)
    if lon > max_lon:
        lon -= 360.
    if lon < min_lon:
        lon += 360.
    i = min(int((np.floor(lat / res) * res - min_lat) / res), table.shape[0] - 2)
    j = min(int((np.floor(lon / res) * res - min_lon) / res), table.shape[1] - 2)
    lat_s = min(max((lat - (min_lat + i * res)) / res, 0.), 1.)
    lon_s = min(max((lon - (min_lon + j * res)) / res, 0.), 1.)
    d_min = lon_s * (table[i, j + 1] - table[i, j]) + table[i, j]
    d_max = lon_s * (table[i + 1, j + 1] - table[i + 1, j]) + table[i + 1, j]
    v = (lat_s * (d_max - d_min) + d_min) * scale
    return v * 1e-5 if what == "totalintensity" else np.radians(v)


# ------------------------------------------------------------------------------------------------
# Sample selection

MAX_GYRO_GAP = 0.2     # s, longer gyro gaps split the integration


def gyro_covered(gyro_t, t, max_gap=MAX_GYRO_GAP):
    """Samples at times t with gyro samples less than max_gap before and after (no extrapolation of the
    gyro integration over a gap)."""
    i = np.searchsorted(gyro_t, t, side="right")
    ok = (i > 0) & (i < len(gyro_t))
    ic = np.clip(i, 1, len(gyro_t) - 1)
    return ok & (t - gyro_t[ic - 1] <= max_gap) & (gyro_t[ic] - t <= max_gap)


def select_samples(d, t_start=None, t_end=None, min_height=5., rate=20., verbose=False):
    """Indices of the magnetometer samples to use: time range, gyro around the sample, height above
    the ground (the field is often disturbed near the takeoff spot), decimated to about rate (Hz)."""
    t = d["mag_t"]
    sel = np.ones(len(t), dtype=bool)
    if t_start is not None:
        sel &= t >= t_start
    if t_end is not None:
        sel &= t <= t_end
    info = []
    cov = gyro_covered(d["gyro_t"], t)
    gap = np.count_nonzero(sel & ~cov & (t >= d["gyro_t"][0]) & (t <= d["gyro_t"][-1]))
    if gap:
        info.append(f"{gap} samples in gyro gaps (> {MAX_GYRO_GAP:g} s) left out")
    sel &= cov
    if min_height and min_height > 0:
        if d.get("up_t") is not None and len(d["up_t"]):
            ht, h, src = d["up_t"], d["up"], "INS height"
        elif d.get("gps_t") is not None and len(d["gps_t"]):
            ht, h, src = d["gps_t"], d["hmsl"], "GNSS height"
        else:
            ht = None
        if ht is None:
            info.append("Warning: no height in the log, all samples used (no ground filter)")
        else:
            ground = np.percentile(h, 2)
            hgt = np.interp(t, ht, h - ground)
            above = sel & (hgt >= min_height)
            if np.count_nonzero(above) < 0.1 * np.count_nonzero(sel) or np.count_nonzero(above) < 200:
                info.append(f"Warning: less than 10% of the samples above {min_height:g} m over the ground at "
                            f"{ground:.1f} m ({src}, 2nd percentile), all samples used (no ground filter)")
            else:
                info.append(f"{np.count_nonzero(above)} of {np.count_nonzero(sel)} samples above {min_height:g} m "
                            f"over the ground at {ground:.1f} m ({src}, 2nd percentile)")
                sel = above
    idx = np.flatnonzero(sel)
    if rate and len(idx) > 1:
        dt = np.median(np.diff(t[idx]))
        step = max(1, int(round(1. / (rate * dt)))) if dt > 0 else 1
        idx = idx[::step]
    return idx, info


# rotation excitation: spread of the rotation axes (second / first), see rotation_excitation
EXCITATION_ERROR = 0.1
EXCITATION_WARN = 0.2


def rotation_excitation(gyro_t, gyro, t, dt=0.5):
    """Spread of the rotation axes of the motion at the samples t: square roots of the eigenvalues of
    sum w w^T (w: the gyro averaged over dt, against the noise) relative to the largest, sorted, and the
    eigenvectors. The calibration needs rotations about two axes: with the second near 0 the vehicle
    turns about one body axis only (hand turning about one axis, hover, turns at a constant bank angle
    without roll or pitch motion) and the calibration is undetermined."""
    t = np.sort(t)
    edges = np.arange(t[0], t[-1] + dt, dt)
    if len(edges) < 2:
        edges = np.array([t[0], t[0] + dt])
    gi = np.searchsorted(gyro_t, edges)
    cs = np.vstack([np.zeros((1, 3)), np.cumsum(gyro, axis=0)])
    counts = np.diff(gi)
    sums = cs[gi[1:]] - cs[gi[:-1]]
    has = np.zeros(len(edges) - 1, dtype=bool)
    has[np.clip(np.searchsorted(edges, t, side="right") - 1, 0, len(edges) - 2)] = True
    ok = has & (counts > 0)
    w = sums[ok] / counts[ok][:, None]
    lam, vec = np.linalg.eigh(w.T @ w)
    lam, vec = lam[::-1], vec[:, ::-1]
    return np.sqrt(np.maximum(lam, 0.) / max(lam[0], 1e-30)), vec


# ------------------------------------------------------------------------------------------------
# Gyro integration

class GyroIntegration:
    """Rotation of the body from the gyros (with a bias removed), for the windows of samples."""

    def __init__(self, gyro_t, gyro, t, window, max_gap=MAX_GYRO_GAP):
        self.gyro_t, self.gyro, self.t = gyro_t, gyro, t
        # windows: split at gyro gaps and every `window` seconds
        gaps = np.flatnonzero(np.diff(gyro_t) > max_gap)
        seg_edges = np.concatenate([[gyro_t[0]], gyro_t[gaps + 1], [np.inf]])
        seg = np.searchsorted(seg_edges, t, side="right") - 1
        wid = np.zeros(len(t), dtype=int)
        for s in np.unique(seg):
            i = np.flatnonzero(seg == s)
            dur = t[i[-1]] - t[i[0]]
            nwin = max(1, int(round(dur / window)))         # windows of equal length in a segment
            wid[i] = np.minimum(((t[i] - t[i[0]]) / max(dur, 1e-9) * nwin).astype(int), nwin - 1) + s * 100000
        _, self.wid = np.unique(wid, return_inverse=True)
        self.nw = self.wid.max() + 1 if len(t) else 0
        self.first = np.array([np.flatnonzero(self.wid == w)[0] for w in range(self.nw)])
        lo, hi = t.min(), t.max()
        g = (gyro_t >= lo - 1.) & (gyro_t <= hi + 1.)
        self.gi = np.flatnonzero(g)

    def rotations(self, bias):
        """C_k (body rotation since the window start: v_start = C_k v_k) and J_k (body frame
        sensitivity to a gyro bias error, see the module doc) at the samples."""
        gt, w = self.gyro_t[self.gi], self.gyro[self.gi] - bias
        dt = np.diff(gt)
        wm = 0.5 * (w[1:] + w[:-1])
        q = np.vstack([[1., 0., 0., 0.], quat_scan(quat_of_rotvec(wm * dt[:, None]))])
        R = rmat_of_quat(q)
        G = np.concatenate([np.zeros((1, 3, 3)), np.cumsum(0.5 * (R[1:] + R[:-1]) * dt[:, None, None], axis=0)])
        # at the sample times (rate of the last gyro sample for the remainder)
        i = np.clip(np.searchsorted(gt, self.t, side="right") - 1, 0, len(gt) - 1)
        tau = self.t - gt[i]
        Rk = R[i] @ rmat_of_rotvec(w[i] * tau[:, None])
        Gk = G[i] + R[i] * tau[:, None, None]
        f = self.first[self.wid]
        C = np.einsum("kji,kjl->kil", Rk[f], Rk)                 # R_start^T R_k
        Grel = np.einsum("kji,kjl->kil", Rk[f], Gk - Gk[f])
        J = np.einsum("kji,kjl->kil", C, Grel)                    # C_k^T Grel_k
        return C, J


# ------------------------------------------------------------------------------------------------
# Fit

def fit_linear(m, cur, C, wid, nw, current=True):
    """Homogeneous least squares: G_k g - C_k^T f_w = 0 with G_k g = A m_k - a - e I_k, smallest singular
    vector of the whole problem (|g|^2 + sum |f_w|^2 = 1). The field direction of each window is eliminated:
    f_w = sum C_k G_k g / n_w (C_k rotations), which leaves a generalized eigenproblem in g = (A, a, e) only,
    with memory O(samples). Returns A (3x3), n, c and the field directions (up to a common sign)."""
    from scipy import linalg
    K = len(m)
    ne = 3 if current else 0
    ng = 12 + ne
    G = np.zeros((K, 3, ng))
    for a in range(3):
        G[:, a, 3 * a:3 * a + 3] = m
        G[:, a, 9 + a] = -1.
        if current:
            G[:, a, 12 + a] = -cur
    B = np.zeros((nw, 3, ng))
    np.add.at(B, wid, np.einsum("kij,kjl->kil", C, G))     # sum over the window of C_k G_k
    n_w = np.bincount(wid, minlength=nw).astype(float)
    BtB = np.einsum("wil,wim->wlm", B, B)
    M = np.einsum("kil,kim->lm", G, G) - np.einsum("wlm,w->lm", BtB, 1. / n_w)    # residual
    N = np.eye(ng) + np.einsum("wlm,w->lm", BtB, 1. / n_w ** 2)                   # |g|^2 + sum |f_w|^2
    D = 1. / np.sqrt(np.maximum(np.diag(M), 1e-30))       # column scaling, for the numerics only
    M, N = D[:, None] * M * D[None, :], D[:, None] * N * D[None, :]
    _, V = linalg.eigh(0.5 * (M + M.T), 0.5 * (N + N.T))
    g = D * V[:, 0]
    F = np.einsum("wil,l->wi", B, g) / n_w[:, None]
    A = g[:9].reshape(3, 3)
    s = np.mean(np.linalg.norm(F, axis=1))
    A, a, e, F = A / s, g[9:12] / s, (g[12:15] / s if current else np.zeros(3)), F / s
    Ainv = np.linalg.inv(A)
    return A, Ainv @ a, Ainv @ e, F / np.linalg.norm(F, axis=1)[:, None]


def decompose(A, sign_ref=None, Q_fixed=None):
    """A = Q diag(s) with Q a rotation (or Q_fixed): s_j = +-|column j|, with the signs of
    sign_ref, else positive (with one axis flipped for a mirrored sensor, the one giving the
    rotation closest to identity)."""
    if Q_fixed is not None:
        return Q_fixed, np.diag(Q_fixed.T @ A).copy()
    s = np.linalg.norm(A, axis=0)
    if sign_ref is not None:
        s = s * np.where(np.asarray(sign_ref) < 0, -1., 1.)
    if np.linalg.det(A / s) < 0:
        cands = []
        for j in range(3):
            sj = s.copy()
            sj[j] *= -1
            cands.append((np.trace(nearest_rotation(A / sj)), j, sj))
        s = max(cands, key=lambda c: c[0])[2]
    return nearest_rotation(A / s), s


def _tangent_basis(F):
    """Two unit vectors orthogonal to each row of F."""
    a = np.where(np.abs(F[:, [0]]) < 0.9, np.array([[1., 0., 0.]]), np.array([[0., 1., 0.]]))
    u = np.cross(F, a)
    u /= np.linalg.norm(u, axis=1)[:, None]
    return u, np.cross(F, u)


def refine(m, cur, C, J, wid, nw, Q0, s0, n0, c0, F0, current=True, rotation=True, loss="soft_l1", f_scale=0.03):
    """Nonlinear least squares of the IMU model (Q, s, n, c), a gyro bias correction (first order)
    and the field directions. Returns the parameters, the gyro bias correction and the solution."""
    U, V = _tangent_basis(F0)
    nr = 3 if rotation else 0
    nc = 3 if current else 0
    ng = nr + 3 + 3 + nc + 3          # rotation, scale, neutral, current, gyro bias
    sref = np.abs(s0)

    def unpack(p):
        i = 0
        rho = p[i:i + nr] if rotation else np.zeros(3); i += nr
        s = s0 * (1. + p[i:i + 3]); i += 3
        n = n0 + p[i:i + 3] / sref; i += 3
        c = c0 + (p[i:i + nc] / sref / 100. if current else 0.); i += nc
        db = p[i:i + 3]; i += 3
        ab = p[i:].reshape(-1, 2)
        F = F0 + ab[:, [0]] * U + ab[:, [1]] * V
        F /= np.linalg.norm(F, axis=1)[:, None]
        Q = rmat_of_rotvec(rho) @ Q0
        return Q, s, n, c, db, F

    def residuals(p):
        Q, s, n, c, db, F = unpack(p)
        h = ((m - n - np.outer(cur, c)) * s) @ Q.T
        y = np.einsum("kji,kj->ki", C, F[wid])
        y = y + np.cross(J @ db, y)
        return (h - y).ravel()

    K = len(m)
    sp = sparse.lil_matrix((3 * K, ng + 2 * nw), dtype=int)
    sp[:, :ng] = 1
    for a in range(3):
        rows = np.arange(K) * 3 + a
        sp[rows, ng + 2 * wid] = 1
        sp[rows, ng + 2 * wid + 1] = 1
    p0 = np.zeros(ng + 2 * nw)
    sol = optimize.least_squares(residuals, p0, jac_sparsity=sp, loss=loss, f_scale=f_scale, x_scale="jac",
                                 method="trf", tr_solver="lsmr", max_nfev=200)
    return unpack(sol.x), sol, ng


def calibrate(m, cur, gyro_t, gyro, t, window=20., iters=4, current=True, rotation=True, norm_gate=0.1,
              sign_ref=None, A_ref=None, Q_fixed=None, verbose=False, log=print):
    """Gyro-aided calibration of raw magnetometer samples m (sensor frame) at times t, with the
    battery current cur at the same times and the body frame gyro (gyro_t, gyro in rad/s).

    Returns a dict: Q (sensor to body rotation), scale, neutral, current_scale, gyro_bias,
    residual (rms, unit field), used (mask of the samples kept), windows, sigma (1-sigma
    approximations of the parameters) and the solution of the last refinement.
    Without rotation, the rotation stays Q_fixed (sensor to body, the one of the flight).
    A_ref (raw to body of the calibration of the flight) gives the sign of the solution.
    With current, cur must vary (current_usable); samples without the gyro around them are left out."""
    if current and not current_usable(cur):
        raise ValueError("current compensation without a varying current (range below 1 A): use current=False")
    if not current:
        cur = np.zeros(len(t))
    if not rotation and Q_fixed is None:
        raise ValueError("calibration without rotation needs the rotation of the flight (Q_fixed)")
    keep = gyro_covered(gyro_t, t)
    if np.count_nonzero(keep) < 10:
        raise ValueError("no samples with the gyro around them")
    bias = np.zeros(3)
    res = None
    for it in range(iters):
        gi = GyroIntegration(gyro_t, gyro, t[keep], window)
        C, J = gi.rotations(bias)
        mk, ck = m[keep], cur[keep]
        if it == 0:
            A, n, c, F = fit_linear(mk, ck, C, gi.wid, gi.nw, current)
            ref = A_ref if A_ref is not None else None
            if (ref is not None and np.trace(ref.T @ A) < 0) or (ref is None and np.linalg.det(A) < 0):
                A, F = -A, -F
            Q, s = decompose(A, sign_ref, None if rotation else Q_fixed)
            if verbose:
                log(f"  linear fit: {gi.nw} windows, {len(mk)} samples")
        else:
            # field directions for the new windows and gyro bias
            h = ((mk - n - np.outer(ck, c)) * s) @ Q.T
            F = np.array([np.einsum("kji,ki->j", C[gi.wid == w], h[gi.wid == w]) for w in range(gi.nw)])  # C_k h_k
            F /= np.linalg.norm(F, axis=1)[:, None]
        (Q, s, n, c, db, F), sol, ng = refine(mk, ck, C, J, gi.wid, gi.nw, Q, s, n, c, F, current, rotation)
        bias = bias + db
        # field norm outliers (e.g. near steel or power lines)
        h_all = ((m - n - np.outer(cur, c)) * s) @ Q.T
        new_keep = (np.abs(np.linalg.norm(h_all, axis=1) - 1.) < norm_gate) & gyro_covered(gyro_t, t)
        r = sol.fun.reshape(-1, 3)
        rms = np.sqrt(np.mean(np.sum(r ** 2, axis=1)))
        if verbose:
            log(f"  iteration {it + 1}: residual rms {rms:.4f}, gyro bias {np.round(np.degrees(bias), 3)} deg/s, "
                f"norm outliers {np.count_nonzero(~new_keep)}"
                + ("" if sol.status > 0 else f", refinement stopped after {sol.nfev} evaluations"))
        res = dict(Q=Q, scale=s, neutral=n, current_scale=c, gyro_bias=bias, residual=rms, used=keep.copy(),
                   windows=gi.nw, sol=sol, ng=ng, current=current, rotation=rotation,
                   converged=sol.status > 0, nfev=sol.nfev)
        if np.count_nonzero(new_keep) > 0.5 * len(t):
            keep = new_keep
    res["sigma"] = _sigma(res, m[res["used"]], cur[res["used"]])
    return res


def current_usable(cur):
    """The current varies enough for the current compensation to be estimated."""
    return cur is not None and len(cur) > 0 and np.ptp(cur) >= 1.


def _sigma(res, m, cur):
    """Approximate 1-sigma of the parameters from the Gauss-Newton covariance, scaled with the
    residual variance and inflated for the correlation of the residuals in time. The marginal
    covariance of the calibration is the inverse of the Schur complement of the field directions
    (2x2 blocks, one per window), from the sparse Jacobian. A parameter in a direction the data
    doesn't determine (singular Schur complement) gets an infinite sigma, and 'undetermined' lists it."""
    sol, ng = res["sol"], res["ng"]
    J = sparse.csr_matrix(sol.jac)
    r = sol.fun.reshape(-1, 3)
    dof = max(sol.fun.size - len(sol.x), 1)
    var = max(np.sum(sol.fun ** 2) / dof, 1e-8)
    rho1 = np.mean([np.corrcoef(r[:-1, a], r[1:, a])[0, 1] for a in range(3)]) if len(r) > 3 else 0.
    rho1 = min(max(np.nan_to_num(rho1), 0.), 0.99)
    inflate = (1. + rho1) / (1. - rho1)
    Jg = J[:, :ng].toarray()                     # 3K x ng
    Jw = J[:, ng:]
    nw = Jw.shape[1] // 2
    A = Jg.T @ Jg
    Bt = np.asarray((Jw.T @ Jg)).reshape(nw, 2, ng)
    Dw = (Jw.T @ Jw).tocsr()
    d0, d1, d01 = Dw.diagonal()[0::2], Dw.diagonal()[1::2], Dw.diagonal(1)[0::2]
    Dinv = np.empty((nw, 2, 2))
    for w in range(nw):
        Dinv[w] = np.linalg.pinv(np.array([[d0[w], d01[w]], [d01[w], d1[w]]]))
    S = A - np.einsum("wia,wij,wjb->ab", Bt, Dinv, Bt)
    S = 0.5 * (S + S.T)
    dg = np.sqrt(np.maximum(np.diag(S), 0.))
    undetermined = dg <= 1e-12 * max(dg.max(), 1e-30)
    dn = np.where(undetermined, 1., dg)
    lam, V = np.linalg.eigh(S / np.outer(dn, dn))
    null = lam < 1e-10 * max(lam.max(), 1e-30)
    if np.any(null):
        undetermined |= np.any(np.abs(V[:, null]) > 0.1, axis=1)
    lam = np.maximum(lam, 1e-10 * max(lam.max(), 1e-30))
    cov = (V / lam) @ V.T / np.outer(dn, dn) * var * inflate
    sd = np.where(undetermined, np.inf, np.sqrt(np.maximum(np.diag(cov), 0.)))
    names = (["rotation"] * 3 if res["rotation"] else []) + ["scale"] * 3 + ["neutral"] * 3 \
        + (["current_scale"] * 3 if res["current"] else []) + ["gyro_bias"] * 3
    i = 0
    out = {}
    if res["rotation"]:
        out["rotation"] = sd[0:3]; i = 3            # rad
    out["scale"] = sd[i:i + 3]; i += 3              # relative
    out["neutral"] = sd[i:i + 3]; i += 3            # unit field
    if res["current"]:
        out["current_scale"] = sd[i:i + 3] / 100.; i += 3     # unit field per A
    out["gyro_bias"] = sd[i:i + 3]
    out["undetermined"] = sorted({f"{names[j]} {'xyz'[j % 3]}" for j in np.flatnonzero(undetermined)})
    return out


def plausibility(res, raw, cal=None, strength=None, rotation_explicit=False, R_bs0=None):
    """Errors and warnings of a calibration (res of calibrate, raw: the raw samples) that can't be right,
    e.g. a fit that fell into a degenerate solution: undetermined parameters, axis scales far apart, a
    neutral out of the int32 range or far from the raw values, a scale far from the one of the flight
    calibration (cal, with its strength), a large rotation change (an error if the rotation of the flight
    was set, rotation_explicit, else a warning: it was only the identity)."""
    errors, warnings = [], []
    s, n = np.asarray(res["scale"]), np.asarray(res["neutral"])
    sig = res.get("sigma")
    if sig is not None and sig.get("undetermined"):
        errors.append("undetermined by the motion: " + ", ".join(sig["undetermined"]))
    sa = np.abs(s)
    if not np.all(np.isfinite(sa)) or np.min(sa) <= 0. or np.max(sa) > 2. * np.min(sa):
        errors.append(f"the scales of the axes differ by more than 2x (scale_f {np.round(s * 2. ** MAG_FRAC, 4)})")
    if not np.all(np.isfinite(n)) or np.any(np.abs(n) > 2. ** 31 - 1):
        errors.append("neutral out of the int32 range")
    elif np.all(np.isfinite(sa)) and np.median(sa) > 0.:
        off = np.abs(n - np.median(raw, axis=0)) * np.median(sa)       # in field units
        if np.any(off > 3.):
            errors.append(f"neutral {np.round(n).astype(np.int64)} is up to {off.max():.3g} times the field away "
                          "from the raw values")
    if cal is not None and cal["calibrated"].get("scale_f"):
        r = s / cal["scale"]
        if np.any(r <= 0.):
            errors.append("scale sign of axis " + ", ".join("xyz"[i] for i in np.flatnonzero(r <= 0.))
                          + " differs from the flight calibration")
        else:
            lo, hi, what = 0.5, 2., "flight calibration"
            if strength and cal.get("strength") and 0.1 < cal["strength"] < 1.:
                r = r * strength / cal["strength"]       # same field strength
                lo, hi, what = 0.67, 1.5, "flight calibration (for the same field strength)"
            bad = (r < lo) | (r > hi)
            if np.any(bad):
                errors.append(f"scale of axis {', '.join('xyz'[i] for i in np.flatnonzero(bad))} "
                              f"{np.round(r[bad], 3)} times the one of the {what}")
    if R_bs0 is not None and res.get("rotation", True):
        R_bs = res["Q"].T
        ang = np.degrees(np.arccos(np.clip((np.trace(R_bs @ R_bs0.T) - 1.) / 2., -1., 1.)))
        if ang > 30.:
            if rotation_explicit:
                errors.append(f"rotation {ang:.0f} deg from the one of the flight calibration")
            else:
                warnings.append(f"rotation {ang:.0f} deg from the identity (the flight calibration has no rotation): "
                                "check the mounting of the magnetometer")
    return errors, warnings


def heading_error(m_body, att, decl, order="ZYX"):
    """Tilt compensated magnetic heading minus the heading of the attitude (rad), with the
    attitude (phi, theta, psi) and the declination. order: of the eulers, 'ZYX' (the pprz eulers,
    ATTITUDE) or 'ZXY' (stateGetNedToBodyEulersZxy_f: ROTORCRAFT_FP with guidance_indi_hybrid),
    ned to body R = R_y(theta) R_x(phi) R_z(psi) (float_rmat_of_eulers_312)."""
    phi, theta, psi = att[:, 0], att[:, 1], att[:, 2]
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta)
    bx, by, bz = m_body[:, 0], m_body[:, 1], m_body[:, 2]
    if order == "ZYX":
        mx = ct * bx + sf * st * by + cf * st * bz
        my = cf * by - sf * bz
    elif order == "ZXY":
        mx = ct * bx + st * bz
        my = cf * by + sf * (st * bx - ct * bz)
    else:
        raise ValueError(f"unknown euler order {order}")
    return wrap(decl - np.arctan2(my, mx) - psi)


def interp_angles(t, tx, a):
    return np.column_stack([wrap(np.interp(t, tx, np.unwrap(a[:, i]))) for i in range(a.shape[1])])
