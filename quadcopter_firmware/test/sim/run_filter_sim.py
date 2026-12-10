#!/usr/bin/env python3
"""Runs the filter simulator over the scenario lists in scenarios/ and writes out/filter/<set>/<scenario>.txt.

usage: run_filter_sim.py [--check | --update-reference] [--bin NAME] [--workers N] [--out DIR]
                         [set[:nseeds] ...] [-- extra parameters appended to every scenario]

  no set given        every set with its usual number of noise sequences (327 scenarios, 3468 flights, about
                      2 minutes with 10 workers)
  --check             afterwards compare every result with reference/filter_sim.sha256: any difference means the
                      filter (or the simulator) behaves differently from when the reference was made
  --update-reference  rewrite the reference from this run (only with the usual sets and seeds, no extra parameters)
  --bin NAME          binary in bin/ (default filter_sim; build.sh <name> <dir> makes filter_sim_<name>)

A scenario line is  <name> | <scoring window> | <parameters>.  Each result file holds, per noise sequence, RES lines
(estimate minus truth per window: tilt, yaw, altitude, vertical speed, RMS and maximum) and one DIAG line (the
filter's own counters). summarize_filter_sim.py turns them into a table.
"""
import concurrent.futures as cf, hashlib, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
SEEDS = {'a_boot': 8, 'b_basic': 8, 'c_vib': 40, 'd2_gyroyaw': 20, 'd_mag': 12, 'e_range': 10, 'f2_barostep': 10, 'f_baro': 10,
         'g_timing': 10, 'h_faults': 6, 'i_poke': 8, 'j2_turn': 8, 'j_aggr': 6, 'k_misc': 8, 'l_final': 12}
REF = os.path.join(HERE, 'reference', 'filter_sim.sha256')

def scenarios(name):
    for line in open(os.path.join(HERE, 'scenarios', name + '.txt')):
        line = line.strip()
        if line and not line.startswith('#'):
            tag, win, params = [x.strip() for x in line.split('|', 2)]
            yield tag, win, params

def main():
    args = sys.argv[1:]
    extra = []
    if '--' in args:
        i = args.index('--'); extra = args[i + 1:]; args = args[:i]
    check = '--check' in args; update = '--update-reference' in args
    args = [a for a in args if a not in ('--check', '--update-reference')]
    opt = {'--bin': 'filter_sim', '--workers': '10', '--out': os.path.join(HERE, 'out', 'filter')}
    for k in list(opt):
        if k in args:
            i = args.index(k); opt[k] = args[i + 1]; del args[i:i + 2]
    sets = [(a.split(':')[0], int(a.split(':')[1]) if ':' in a else SEEDS[a.split(':')[0]]) for a in args] or sorted(SEEDS.items())
    usual = all(SEEDS.get(s) == n for s, n in sets) and not extra
    if (check or update) and not usual:
        sys.exit('--check and --update-reference need the usual seeds and no extra parameters')
    if update and len(sets) != len(SEEDS):
        sys.exit('--update-reference needs every set')
    binary = os.path.join(HERE, 'bin', opt['--bin'])
    if not os.path.exists(binary):
        sys.exit(binary + ' does not exist: run ./build.sh first')
    jobs = [(s, n, tag, params) for s, n in sets for tag, _, params in scenarios(s)]
    def run(job):
        s, n, tag, params = job
        simargs = ['tag=' + tag, 'nseeds=%d' % n, 'seed=1'] + params.split() + extra
        r = subprocess.run([binary] + simargs, capture_output=True, text=True)
        os.makedirs(os.path.join(opt['--out'], s), exist_ok=True)
        open(os.path.join(opt['--out'], s, tag + '.txt'), 'w').write(' '.join(simargs) + '\n' + r.stdout)
        return '%s/%s' % (s, tag), r.returncode, hashlib.sha256(r.stdout.encode()).hexdigest()
    t0 = time.time(); got = {}; failed = 0
    with cf.ThreadPoolExecutor(max_workers=int(opt['--workers'])) as ex:
        for key, rc, h in ex.map(run, jobs):
            got[key] = h
            if rc != 0:
                failed += 1; print('NONZERO EXIT %d: %s' % (rc, key))
    print('%d scenarios, %d failed, %.0f s -> %s' % (len(jobs), failed, time.time() - t0, opt['--out']))
    if update:
        open(REF, 'w').write(''.join('%s  %s\n' % (got[k], k) for k in sorted(got)))
        print('reference rewritten: ' + REF)
    if check:
        ref = dict(reversed(l.split()) for l in open(REF))
        diff = sorted(k for k in got if ref.get(k) != got[k])
        print('%d of %d scenarios differ from the reference%s' % (len(diff), len(got), ': ' + ' '.join(diff) if diff else ''))
        sys.exit(1 if diff or failed else 0)
    sys.exit(1 if failed else 0)

if __name__ == '__main__':
    main()
