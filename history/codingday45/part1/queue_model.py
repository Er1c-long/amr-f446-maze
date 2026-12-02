"""Exact discrete-event model for Part 1's stated ideal timing assumptions.
Not a measurement of FreeRTOS execution. Standard-library-only Python 3.
"""
from collections import deque
import csv
from pathlib import Path


def simulate(capacity=3, end=180, period=20, service=47):
    q, rows, retrieved, rejected = deque(), [], [], []
    busy_until = None
    previous = -1
    for t in range(0, end + 1, period):
        while busy_until is not None and busy_until <= t:
            when = busy_until
            if q:
                retrieved.append((when, q.popleft()))
                busy_until = when + service
            else:
                busy_until = None
        sample = t // period + 1
        lost = ''
        if busy_until is None:
            retrieved.append((t, sample))
            busy_until = t + service
        elif capacity is None or len(q) < capacity:
            q.append(sample)
        else:
            lost = sample
            rejected.append((t, sample))
        rows.append(dict(time_ms=t, produced=sample,
                         retrieved=';'.join(f'S{s}@{at}' for at, s in retrieved if previous < at <= t),
                         waiting=' '.join(f'S{s}' for s in q), occupancy=len(q), rejected=lost))
        previous = t
    return rows, retrieved, rejected


def selftest():
    rows, got, lost = simulate()
    assert got == [(0, 1), (47, 2), (94, 3), (141, 4)]
    assert lost == [(120, 7), (140, 8), (180, 10)]
    assert [r['occupancy'] for r in rows] == [0, 1, 2, 2, 3, 3, 3, 3, 3, 3]
    unlimited, got, lost = simulate(None)
    assert len(unlimited) == 10 and len(got) == 4 and not lost
    assert max(r['occupancy'] for r in unlimited) == 6
    assert not simulate(6)[2]
    assert simulate(5)[2]
    assert simulate(6, end=1000)[2]  # Finite queue cannot fix rate mismatch.
    assert not simulate(1, end=10000, service=20)[2]


if __name__ == '__main__':
    selftest()
    for capacity in (3, 6):
        rows, _, _ = simulate(capacity)
        p = Path(__file__).with_name(f'queue_capacity_{capacity}.csv')
        with p.open('w', encoding='utf-8-sig', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print('PASS: exact timeline, rejection events, capacity 6 and rate stability checks')

