"""Closed-loop regression using only the standard library. All traces are temporary."""
import csv
import math
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from campaign import ARMS, wave


def check(exe, folder):
    opts = [wave(name, s) for name, s in ARMS.items()]
    opts.append('out=steady.csv pwm=1 pre=1.6')
    opts.extend([wave('low_idle', 'low=1'), wave('low_active', 'low=1 pre=3'),
                 wave('back', 'reverse=1 pre=1.6 post=2.5')])
    (folder/'batch.txt').write_text('\n'.join(opts), encoding='ascii')
    subprocess.run([exe, 'batch=batch.txt', 'jobs=3'], cwd=folder, check=True)
    amplitudes = {}
    for name in [*ARMS, 'steady']:
        with (folder/(name+'.csv')).open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == 20000, name
        assert all(math.isfinite(float(r['p_P'])) for r in rows)
        arm = [float(r['t']) for r in rows if int(r['fire'])]
        if name in ('gfl', 'gfm', 'steady'):
            assert not arm
        else:
            assert .4 < min(arm) < .41
            assert abs(float(rows[8600]['estimate'])-1.60) < .002
            assert float(rows[-1]['a']) == 1.
        trace = [float(r['p_P']) for r in rows]
        def span(values):
            return max(values) - min(values)
        amplitudes[name] = span(trace[8600:10801])
        assert span(trace[17000:]) < .001
    assert amplitudes['steady'] < .001
    assert .91 < amplitudes['auto'] < .98
    assert amplitudes['auto'] > 5*max(amplitudes[k] for k in ARMS if k != 'auto')
    for name, initial, final, event in [('low_idle', 0, 0, False), ('low_active', 0, 1, True), ('back', 1, 0, True)]:
        with (folder/(name+'.csv')).open(newline='') as stream:
            rows = [(float(r['a']), int(r['fire'])) for r in csv.DictReader(stream)]
        assert rows[0] == (initial, 0) and rows[-1] == (final, event), name
        assert all((y[0]-x[0])*(final-initial) >= 0 for x, y in zip(rows, rows[1:]))
    if sys.platform == 'win32':
        subprocess.run([exe, 'out=triple.csv', 'pwm=1', 'ipc=1'], cwd=folder, check=True)
        assert (folder/'triple.csv').read_bytes() == (folder/'auto.csv').read_bytes()
    print('PV feedback power, pk-pk (pu)', amplitudes)


if __name__ == '__main__':
    with TemporaryDirectory() as tmp:
        check(Path(sys.argv[1]).resolve(), Path(tmp))

