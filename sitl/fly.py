"""Fly the circuit in ArduPlane SITL and log every guidance step.

    --mode guided   our guidance: path manager + vector field + course hold, bank command sent with
                    SET_ATTITUDE_TARGET in GUIDED mode; ArduPlane tracks the bank and holds height and
                    speed with TECS.
    --mode auto     baseline: the same waypoints as an AUTO mission flown by ArduPlane's own L1 controller.

Both runs take off in AUTO, climb to the mission altitude, then fly config.mission.laps laps.
The log is a CSV with the EKF estimate, the simulator's true position and the guidance signals.

Run (SITL already listening on --connect): python -m sitl.fly --mode guided --out runs/calm
"""
import argparse
import csv
import math
import os
import time

import numpy as np
import yaml
from pymavlink import mavutil

from guidance.follower import Follower, Gains
from guidance.paths import fillet_path, turn_radius

C = mavutil.mavlink
ROLL_ONLY = 0b11000110   # SET_ATTITUDE_TARGET type_mask: use roll from q only (ArduPlane convention)
R_EARTH = 6378137.0


def ne_to_latlon(home, n, e):
    lat = home[0] + math.degrees(n / R_EARTH)
    lon = home[1] + math.degrees(e / (R_EARTH * math.cos(math.radians(home[0]))))
    return int(lat * 1e7), int(lon * 1e7)


def latlon_to_ne(home, lat_e7, lon_e7):
    dlat = math.radians(lat_e7 * 1e-7 - home[0])
    dlon = math.radians(lon_e7 * 1e-7 - home[1])
    return dlat * R_EARTH, dlon * R_EARTH * math.cos(math.radians(home[0]))


def set_param(m, name, value):
    for _ in range(5):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value),
                             C.MAV_PARAM_TYPE_REAL32)
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
        if msg and msg.param_id == name and abs(msg.param_value - value) < 1e-3:
            return
    raise RuntimeError(f'could not set {name}')


def interval(m, msg_id, hz):
    m.mav.command_long_send(m.target_system, m.target_component, C.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                            msg_id, 1e6 / hz, 0, 0, 0, 0, 0)


def upload(m, home, items):
    """items: (command, n, e, alt, p1). Item 0 is home, overwritten by the autopilot."""
    m.mav.mission_count_send(m.target_system, m.target_component, len(items), 0)
    while True:
        msg = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], blocking=True, timeout=10)
        if msg is None:
            raise RuntimeError('mission upload timed out')
        if msg.get_type() == 'MISSION_ACK':
            if msg.type != C.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f'mission rejected: {msg.type}')
            return
        cmd, n, e, alt, p1 = items[msg.seq]
        lat, lon = ne_to_latlon(home, n, e)
        m.mav.mission_item_int_send(m.target_system, m.target_component, msg.seq,
                                    C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1, p1, 0, 0, 0, lat, lon, alt, 0)


def wait_ready(m):
    gps = ekf = False
    while not (gps and ekf):
        msg = m.recv_match(type=['GPS_RAW_INT', 'EKF_STATUS_REPORT'], blocking=True, timeout=60)
        if msg is None:
            raise RuntimeError('no GPS/EKF data')
        if msg.get_type() == 'GPS_RAW_INT':
            gps = msg.fix_type >= 3
        else:
            f = msg.flags
            ekf = bool(f & C.EKF_POS_HORIZ_ABS) and not f & C.EKF_CONST_POS_MODE
    time.sleep(3)


def send_bank(m, bank):
    q = [math.cos(bank / 2), math.sin(bank / 2), 0.0, 0.0]
    m.mav.set_attitude_target_send(0, m.target_system, m.target_component, ROLL_ONLY, q, 0, 0, 0, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['guided', 'auto'], required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--config', default='config/sitl_plane.yaml')
    ap.add_argument('--connect', default='tcp:127.0.0.1:5760')
    ap.add_argument('--wind', default='0,0', help='speed m/s, direction it blows FROM in deg')
    ap.add_argument('--turb', type=float, default=0.0, help='SIM_WIND_TURB, m/s')
    a = ap.parse_args()

    cfg = yaml.safe_load(open(a.config))
    home = cfg['site']['home']
    alt, laps, wps = cfg['mission']['altitude'], cfg['mission']['laps'], cfg['mission']['waypoints']
    # Slow climbers take off to a low altitude, then climb in circles over the start of the path,
    # so guidance takes over close to the path instead of far down the runway heading.
    to_alt = cfg['mission'].get('takeoff_altitude', alt)
    takeover = alt - 5
    segs = fillet_path(wps, turn_radius(cfg))
    follower = Follower(segs, Gains.from_config(cfg['guidance']), loop=True)
    rate = cfg['guidance']['rate_hz']

    m = mavutil.mavlink_connection(a.connect, source_system=255)
    m.wait_heartbeat()
    for mid, hz in ((C.MAVLINK_MSG_ID_LOCAL_POSITION_NED, rate), (C.MAVLINK_MSG_ID_ATTITUDE, rate),
                    (C.MAVLINK_MSG_ID_SIMSTATE, rate), (C.MAVLINK_MSG_ID_VFR_HUD, 5),
                    (C.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5), (C.MAVLINK_MSG_ID_MISSION_CURRENT, 2)):
        interval(m, mid, hz)
    spd, wdir = (float(x) for x in a.wind.split(','))
    set_param(m, 'SIM_WIND_SPD', spd)
    set_param(m, 'SIM_WIND_DIR', wdir)
    set_param(m, 'SIM_WIND_TURB', a.turb)
    print('waiting for GPS and EKF', flush=True)
    wait_ready(m)

    W, TO, LU = C.MAV_CMD_NAV_WAYPOINT, C.MAV_CMD_NAV_TAKEOFF, C.MAV_CMD_NAV_LOITER_UNLIM
    items = [(W, 0, 0, 0, 0), (TO, 0, 0, to_alt, 15)]
    if a.mode == 'auto':
        items += [(W, n, e, alt, 0) for _ in range(laps) for n, e in wps]
        items += [(W, *wps[0], alt, 0), (LU, *wps[0], alt, 0)]
    else:
        items += [(LU, *wps[0], alt, 0)]
    upload(m, home, items)
    last_seq = len(items) - 1

    m.set_mode('AUTO')
    while not m.motors_armed():
        m.mav.command_long_send(m.target_system, m.target_component, C.MAV_CMD_COMPONENT_ARM_DISARM,
                                0, 1, 0, 0, 0, 0, 0, 0)
        m.wait_heartbeat(timeout=3)
    print('armed, taking off', flush=True)

    os.makedirs(a.out, exist_ok=True)
    f = open(os.path.join(a.out, 'log.csv'), 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'mode', 'n', 'e', 'd', 'vn', 've', 'true_n', 'true_e', 'roll', 'bank_cmd', 'chi',
                'chi_cmd', 'xtrack', 'seg', 'lap', 'airspeed', 'guiding'])

    guiding, start_seg_done, true_ne, roll, aspd, seq = False, False, (np.nan, np.nan), np.nan, np.nan, 0
    t0, last_print = None, 0.0
    while True:
        msg = m.recv_match(type=['LOCAL_POSITION_NED', 'ATTITUDE', 'SIMSTATE', 'VFR_HUD', 'MISSION_CURRENT',
                                 'STATUSTEXT', 'HEARTBEAT'], blocking=True, timeout=20)
        if msg is None:
            print('no data for 20 s', flush=True)
            break
        k = msg.get_type()
        if k == 'STATUSTEXT':
            print(f'  [{msg.text}]', flush=True)
        elif k == 'ATTITUDE':
            roll = msg.roll
        elif k == 'SIMSTATE':
            true_ne = latlon_to_ne(home, msg.lat, msg.lng)
        elif k == 'VFR_HUD':
            aspd = msg.airspeed
        elif k == 'MISSION_CURRENT':
            seq = msg.seq
        elif k == 'LOCAL_POSITION_NED':
            t = msg.time_boot_ms / 1000
            p, v = (msg.x, msg.y), (msg.vx, msg.vy)
            out = follower.update(p, v)          # in auto mode it only tracks progress along the path
            if a.mode == 'guided' and not guiding and -msg.z > takeover:
                m.set_mode('GUIDED')
                m.mav.command_int_send(m.target_system, m.target_component, C.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                                       C.MAV_CMD_GUIDED_CHANGE_ALTITUDE, 0, 0, 0, 0, 0, 0, 0, 0, alt)
                guiding = True
                print(f'{t:7.1f} s  GUIDED: our guidance has control', flush=True)
            if a.mode == 'auto' and not guiding and seq >= 2:
                guiding = True
                print(f'{t:7.1f} s  AUTO: L1 waypoint navigation has control', flush=True)
            if guiding and a.mode == 'guided':
                send_bank(m, out['bank_cmd'])
            t0 = t0 or t
            w.writerow([f'{t:.2f}', m.flightmode, f'{msg.x:.2f}', f'{msg.y:.2f}', f'{msg.z:.2f}',
                        f'{msg.vx:.2f}', f'{msg.vy:.2f}', f'{true_ne[0]:.2f}', f'{true_ne[1]:.2f}',
                        f'{roll:.4f}', f'{out["bank_cmd"]:.4f}', f'{out["chi"]:.4f}', f'{out["chi_cmd"]:.4f}',
                        f'{out["xtrack"]:.2f}', out['seg'], out['lap'], f'{aspd:.2f}', int(guiding)])
            if int(t) % 10 == 0:
                f.flush()
            if guiding and t - last_print >= 20:
                last_print = t
                print(f'{t:7.1f} s  {m.flightmode:7s} seg {out["seg"]:2d} lap {out["lap"]} '
                      f'xtrack {out["xtrack"]:6.1f} m  bank {math.degrees(roll):5.1f} deg', flush=True)
            done = (follower.laps >= laps) if a.mode == 'guided' else (seq >= last_seq)
            if guiding and done:
                print(f'{t:7.1f} s  finished {laps} laps', flush=True)
                break
    f.close()
    m.set_mode('RTL')


if __name__ == '__main__':
    main()
