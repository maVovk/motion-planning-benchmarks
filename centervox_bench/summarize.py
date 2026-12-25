"""Сводит результаты парных замеров. Проходы с отрицательным номером служат для прогрева."""
import csv
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean, median
import numpy as np

def rows(path):
    with open(path) as f:
        yield from csv.DictReader(f)

def summarize(name, pairs, field="us"):
    data = defaultdict(lambda: defaultdict(list))
    passes = defaultdict(lambda: defaultdict(list))
    raw = {}
    first = {}
    for r in rows(name+'.csv'):
        assert r['correct']=='1'
        scene, m = r['scene'], r['variant']
        t = float(r[field])
        if int(r['pass'])<0:
            first.setdefault(m,t)
            continue
        data[m][scene].append(t)
        passes[m][r['pass']].append(t)
        raw[scene] = int(r['raw'])
    if field!="us":
        name += "-"+field
    med = {m:{k:median(ts) for k,ts in scenes.items()} for m,scenes in data.items()}
    for category in ['all'] + sorted({k.split('_panda')[0][4:] for k in raw}):
        keys = [k for k in raw if category=='all' or k.startswith('all/'+category+'_panda')]
        for m, times in med.items():
            samples = [times[k] for k in keys if k in times]
            if not samples:
                continue
            avg = mean(samples)
            p50,p95 = np.percentile(samples,[50,95])
            ns = 1000*sum(samples)/sum(raw[k] for k in keys if k in times)
            spread = [mean(ts) for ts in passes[m].values()]
            extra = [round(x,2) for x in (first[m],min(spread),max(spread))] if category=='all' else ['']*3
            summary.writerow([name,category,m,len(samples),round(avg,2),round(p50,2),round(p95,2),round(ns,3),*extra])
        for pair in pairs.split():
            a,b = pair.split('/')
            common = [k for k in keys if k in med[a] and k in med[b]]
            ratio = sum(med[a][k] for k in common)/sum(med[b][k] for k in common)
            wins = sum(med[b][k]<med[a][k] for k in common)
            ratios.writerow([name,category,pair,round(ratio,4),wins,len(common)])

with open('summary.csv','w') as f, open('ratios.csv','w') as g:
    summary, ratios = csv.writer(f,lineterminator="\n"), csv.writer(g,lineterminator="\n")
    summary.writerow('run category variant scenes mean_us p50_us p95_us ns_point first_us min_pass_mean_us max_pass_mean_us'.split())
    ratios.writerow('run category ratio speedup second_wins scenes'.split())
    for field in ("us","build_us","total_us"):
        summarize("pipeline","H0/HF HF/H1 H1/V H0/V",field)
    if "--pipeline" in sys.argv:
        sys.exit(0)
    for mode in ('warm','change'):
        summarize('control-'+mode,'H0/H1 F0/F1 H0/F0 H1/F1')
        summarize('extra-'+mode,'D/F1 F1/G F1/V')
    summarize("paired","H1/D D/F1 F1/V H1/V")
    for mm in (31,20,10):
        summarize('sweep-'+str(mm),'F1/B')

points = 3*sum(int(r["raw"]) for r in rows("initial.csv"))
with open("counters.csv","w") as f:
    counters = csv.writer(f,lineterminator="\n")
    counters.writerow(["variant","points","cycles/pt","instructions/pt","branch_misses/pt","cache_misses/pt"])
    for m in "H0 HF H1 F0 F1 D G V B".split():
        stats = Path(f"profiles/{m}.stat").read_text().splitlines()
        values = {r[2]: int(r[0]) for r in csv.reader(stats) if len(r)>2 and r[2].endswith(":u")}
        counters.writerow([m,points,*(round(values[k+":u"]/points,5) for k in
            ("cycles","instructions","branch-misses","cache-misses"))])
