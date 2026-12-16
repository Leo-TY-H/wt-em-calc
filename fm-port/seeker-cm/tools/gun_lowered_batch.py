"""Batch check of the lowered gun routines against the emulated original.

Usage: gun_lowered_batch.py REFERENCE_REPO ACES_EXE [SCENARIO,...]
For each scenario: tools/gun_explore.py runs the game's instructions in Unicorn and dumps
the start and final memory; core/gun_lowered_check (built here with WSL g++) runs the
lowered C++ on the same start memory; tools/gun_lowered_compare.py requires every region
and the service-call list to be identical. Outputs go to
outputs/seeker-cm-recovery/gun-check (ignored by git, small, regenerable).
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / 'outputs' / 'seeker-cm-recovery' / 'gun-check'
import gun_lift

# Unicorn runs for real exactly the routines the lowered source contains
TRACE = ','.join('%x' % a for a in gun_lift.FUNCTIONS if a not in gun_lift.LEAF)
LEAVES = ','.join('%x' % a for a in gun_lift.LEAF)
SCENARIOS = {
    'register': ['--register', '10,2', '--entry-register'],
    'registered': ['--register', '10,2'],        # release after the game's own registration
    # a flare and a chaff round with the records the game's loaders produce: the whole chain
    'flare': ['--register', '10,2', '--create', '--real', '9'],
    'chaff': ['--register', '10,2', '--create', '--real', '10'],
    'flare_moving': ['--register', '10,2', '--create', '--real', '9', '--pose'],
    'chaff_moving': ['--register', '10,2', '--create', '--real', '10', '--pose'],
    'last_round': ['--register', '10,2', '--create', '--real', '9', '--set', 'params+130=0100000001000000', '--set', 'gun+2c0=0100'],
    'release': [],
    'idle': ['--set', 'gun+528=00', '--set', 'gun+52a=00', '--set', 'gun+630=00000000'],
    'empty_stock': ['--set', 'params+130=0000000000000000', '--set', 'gun+2c0=0000'],
    'not_due': ['--set', 'gun+648=00002841'],          # deadline 10.5 s, later than the tick
    'disabled': ['--set', 'owner+f90=0200'],            # owner state that clears +324
    'second_group': ['--set', 'gun+62c=01', '--set', 'params+150=01000000', '--set', 'params+1d0=0500000005000000'],
    # flights of the released round, tick by tick, until the scene drops it
    'flight_flare': ['--register', '10,2', '--create', '--real', '9', '--pose', '--fly', '800'],
    'flight_chaff': ['--register', '10,2', '--create', '--real', '10', '--pose', '--fly', '800'],
    # from 20 m: no contact with flat ground or water, the decoy keeps falling until it expires
    'flight_low': ['--register', '10,2', '--create', '--real', '9', '--pose', '--height', '20', '--fly', '800'],
    # 100 m under the water datum the game removes a decoy 5 s later, whatever its lifetime
    'flight_deep': ['--register', '10,2', '--create', '--real', '10', '--pose', '--height', '-95', '--fly', '800'],
    'no_sync': ['--set', 'config+245c=00'],             # the direct call of the shot routine
}


def wsl(path):
    p = str(path).replace('\\', '/')
    return '/mnt/' + p[0].lower() + p[2:]


def main():
    ref, binary = sys.argv[1], sys.argv[2]
    OUT.mkdir(parents=True, exist_ok=True)
    py = sys.executable
    subprocess.run([py, '-B', str(HERE / 'gun_lift.py'), ref, binary], check=True, capture_output=True)
    build = subprocess.run(['wsl.exe', '--exec', 'g++', '-std=c++17', '-O1', '-ffp-contract=off', '-fno-fast-math', '-fno-math-errno',
                            '-o', wsl(OUT / 'gun_lowered_check'), wsl(ROOT / 'fm-port/seeker-cm/core/gun_lowered_check.cpp')], capture_output=True, text=True)
    if build.returncode:
        print(build.stderr[-2000:]); return 2
    base = json.loads((HERE / 'gun_explore_release.json').read_text())
    bad = 0
    chosen = sys.argv[3].split(',') if len(sys.argv) > 3 else SCENARIOS
    for name, extra in ((n_, SCENARIOS[n_]) for n_ in chosen):
        d = OUT / name
        a = subprocess.run([py, '-B', str(HERE / 'gun_explore.py'), *base, *extra, '--trace', TRACE, '--execute', LEAVES, '--quiet', '--fly-dump' if '--fly' in extra else '--dump', str(d)], capture_output=True, text=True, cwd=HERE)
        fly = (d / 'fly.txt').read_text().split() if '--fly' in extra else []
        original = next((line for line in a.stdout.splitlines() if line.startswith('update:') and not fly or 'active 00' in line), a.stdout[-200:] + a.stderr[-300:])
        b = subprocess.run(['wsl.exe', '--exec', wsl(OUT / 'gun_lowered_check'), wsl(d / 'start.bin'), wsl(d / 'final_lowered.bin'), wsl(d / 'calls_lowered.txt'), *fly], capture_output=True, text=True)
        c = subprocess.run([py, '-B', str(HERE / 'gun_lowered_compare.py'), str(d)], capture_output=True, text=True)
        verdict = c.stdout.strip().splitlines()[-1] if c.stdout.strip() else c.stderr[-300:]
        print('%-13s %s | %s | %s' % (name, verdict, original.strip(), b.stdout.strip()))
        if c.returncode:
            bad += 1
            print('\n'.join('    ' + line[:300] for line in c.stdout.strip().splitlines()[:-1]))
        for f in ('start.bin', 'final_original.bin', 'final_lowered.bin'):  # keep the folder small
            (d / f).unlink(missing_ok=True)
    print('%d scenarios, %d different' % (len(chosen), bad))
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
