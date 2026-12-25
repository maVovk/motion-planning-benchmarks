"""Сверяем хеши SHA-256 всех выходных данных и попарно сравниваем медианы времени для каждой сцены."""
import csv
from collections import defaultdict
from statistics import mean

import numpy as np


def rows(path):
    with open(path) as f:
        yield from csv.DictReader(f)


def key(row):
    return row['scene'], row['index']


refs = {key(r): r for r in rows('baseline.csv')}


def report():
    assert len(refs) == 700
    runs = defaultdict(dict)
    validation = {}
    for r in rows('paired.csv'):
        if r['method'] == 'stock':
            validation[key(r)] = r['validity']
    for path in ('paired.csv', 'lists.csv', 'regular.csv'):
        for r in rows(path):
            scene = key(r)
            for column in ('hash', 'raw', 'kept'):
                assert r[column] == refs[scene][column], (scene, column)
            if path == 'regular.csv':
                continue
            assert r['validity'] == validation[scene], scene
            runs[r['method']][scene, int(r['pass'])] = r

    print('Проверено состояний за проход —', sum(map(len, validation.values())))
    with open('summary.csv', 'w') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow('method passes mean_ms p50_ms p95_ms filter_ms mvt_ms min_pass_ms max_pass_ms'.split())
        times = {}
        for m in ('stock','regular','compact','lists'):
            count = 1 if m=='lists' else 3
            data = runs[m]
            assert len(data) == 700*count
            def values(field):
                return np.array([[int(data[s,j][field])/1e6 for s in refs] for j in range(count)])
            total = values('total_ns')
            t = np.median(total, axis=0)
            times[m] = t
            passes = total.mean(axis=1)
            stats = [t.mean(), *np.percentile(t,[50,95]),
                     np.median(values('filter_ns'),axis=0).mean(),
                     np.median(values('build_ns'),axis=0).mean(), min(passes), max(passes)]
            w.writerow([m, count, *[round(x,5) for x in stats]])
        for a,b in [('stock','regular'),('regular','compact')]:
            print(a,b,'ускорение',times[a].mean()/times[b].mean(),'побед',sum(times[a]>times[b]))
        # Для каждой сцены берём пару замеров, чтобы учесть разную сложность сцен.
        delta = times['regular'] - times['compact']
        rng = np.random.default_rng(42)
        bootstrap = rng.choice(delta, (5000, len(delta))).mean(axis=1)
        print('Экономия времени при уплотнении, мс (среднее и 95%-й бутстреп-интервал по сценам) —',
              delta.mean(), np.percentile(bootstrap,[2.5,97.5]))
        for j in range(3):
            print('Проход',j,{m:round(mean(int(r['total_ns'])/1e6 for (s,p),r in data.items() if p==j),4)
                            for m,data in runs.items() if m!='lists'})
    stages = list(rows('stages.csv'))
    assert len(stages)==700
    print('Среднее время по этапам, мс',{k:mean(int(r[k]) for r in stages)/1e6
                              for k in stages[0] if k.endswith('_ns')})


if __name__ == '__main__':
    report()
