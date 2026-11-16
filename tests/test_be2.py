#!/usr/bin/env python3
# Batch tests of the bleeding-edge-v2 version against Kalico itself
#
#   KLIPPER_DIR=~/kalico python3 tests/test_be2.py
#
# Needs a Kalico bleeding-edge-v2 checkout with the linux MCU built
# (make menuconfig: Linux process; make), for out/klipper.dict. Runs test
# prints in batch mode and compares the steps:
#   push = pull          the same steps as Kalico's own pressure advance
#   push != pull         the same filament, the extruder between the two
#   commands             SET_DUAL_PA, SET_PRESSURE_ADVANCE, re-sync
# each without and with an input smoother on the extruder.
import os, re, subprocess, sys, tempfile
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
KDIR = os.path.expanduser(os.environ.get('KLIPPER_DIR', '~/kalico'))
DICT = os.path.join(KDIR, 'out', 'klipper.dict')
BASE = open(os.path.join(HERE, 'batch', 'printer.cfg')).read()
SHAPER = ("\n[input_shaper]\nshaper_type: smooth_mzv\nshaper_freq_x: 45\n"
          "shaper_freq_y: 40\nenabled_extruders: extruder\n")
DUAL = "\n[dual_pa]\npush_pressure_advance: %s\npull_pressure_advance: %s\n"
E_OIDS = (0, 10)        # extruder_stepper second, extruder

def run(tmp, name, cfg, gcode):
    cp = os.path.join(tmp, name + '.cfg'); open(cp, 'w').write(cfg)
    serial, log = os.path.join(tmp, name + '.serial'), os.path.join(tmp, name + '.log')
    subprocess.run([sys.executable, '-m', 'klippy', cp, '-i', os.path.join(HERE, 'batch', gcode),
                    '-o', serial, '-v', '-d', DICT, '-l', log], cwd=KDIR,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    if 'Traceback' in open(log).read():
        raise AssertionError('%s: error, see %s' % (name, log))
    out = subprocess.run([sys.executable, '-m', 'klippy.parsedump', DICT, serial], cwd=KDIR,
                         capture_output=True, text=True, check=True).stdout
    return steps(out)

def steps(text):
    out, clk, dr = {}, {}, {}
    for line in text.splitlines():
        m = re.match(r'(set_next_step_dir|queue_step|reset_step_clock) oid=(\d+) (.*)', line)
        if not m:
            continue
        cmd, oid = m.group(1), int(m.group(2))
        kv = dict(x.split('=') for x in m.group(3).split())
        if cmd == 'set_next_step_dir':
            dr[oid] = int(kv['dir'])
        elif cmd == 'reset_step_clock':
            clk[oid] = int(kv['clock'])
        else:
            iv, n, add = int(kv['interval']), int(kv['count']), int(kv['add'])
            c = clk.get(oid, 0)
            for i in range(n):
                c += iv
                out.setdefault(oid, []).append((c, 1 if dr.get(oid, 0) else -1))
                iv += add
            clk[oid] = c
    return {oid: (np.array([c for c, _ in s], float), np.cumsum([d for _, d in s]))
            for oid, s in out.items()}

def at(curve, t):
    return curve[1][np.clip(np.searchsorted(curve[0], t, side='right') - 1, 0, None)]

def check(name, ok):
    print('%-4s %s' % ('ok' if ok else 'FAIL', name))
    return ok

def main():
    link = os.path.join(KDIR, 'klippy', 'plugins', 'dual_pa.py')
    if not os.path.exists(link):
        sys.exit('dual_pa is not installed in %s (bash install_be2.sh)' % (KDIR,))
    good = True
    with tempfile.TemporaryDirectory() as tmp:
        for tag, extra in (('', ''), (' + input smoother', SHAPER)):
            pa = lambda k: BASE.replace('pressure_advance: 0.05\n', 'pressure_advance: %s\n' % k) + extra
            stock = run(tmp, 'stock', pa('0.05'), 'print.gcode')
            same = run(tmp, 'same', pa('0.05') + DUAL % ('0.05', '0.05'), 'print.gcode')
            good &= check('push = pull: same steps as Kalico' + tag, all(
                len(stock[o][0]) == len(same[o][0]) and (stock[o][0] == same[o][0]).all()
                for o in stock))
            dual = run(tmp, 'dual', pa('0.05') + DUAL % ('0.0578', '0.0493'), 'print.gcode')
            sp = run(tmp, 'push', pa('0.0578'), 'print.gcode')
            sl = run(tmp, 'pull', pa('0.0493'), 'print.gcode')
            e = 10
            good &= check('push != pull: same filament' + tag,
                          dual[e][1][-1] == stock[e][1][-1])
            t = np.linspace(max(c[e][0][0] for c in (dual, sp, sl)),
                            min(c[e][0][-1] for c in (dual, sp, sl)), 400000)
            d, p, l = at(dual[e], t), at(sp[e], t), at(sl[e], t)
            inside = ((d >= np.minimum(p, l) - 2) & (d <= np.maximum(p, l) + 2)).all()
            good &= check('push != pull: extruder between push and pull' + tag, inside)
            run(tmp, 'cmds', pa('0.05') + DUAL % ('0.0578', '0.0493'), 'cmds.gcode')
            good &= check('commands run' + tag, True)
    sys.exit(0 if good else 1)

if __name__ == '__main__':
    main()
