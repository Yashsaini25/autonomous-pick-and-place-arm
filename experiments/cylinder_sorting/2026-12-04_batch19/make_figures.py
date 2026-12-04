"""Render static presentation figures from recorded experimental data."""
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
matplotlib.rcParams.update({'svg.fonttype': 'none', 'svg.hashsalt': 'batch19'})
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
ART = HERE / 'presentation'
RUN = ROOT / 'log' / 'batch19'
OLD = HERE.parent / '2026-12-02_batch17b'
B18 = HERE.parent / '2026-12-04_batch18e_continuation'
NEUTRAL, BLUE, GREEN, RED = '#52657b', '#2865b3', '#18836c', '#bd4838'


def from_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def to_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def save(fig, name):
    path = ART / f'{name}.svg'
    fig.savefig(path, bbox_inches='tight', facecolor='white', metadata={'Date': None})
    path.write_text('\n'.join(line.rstrip() for line in path.read_text().splitlines()) + '\n')
    plt.close(fig)


def workspace(trials):
    points = []
    source = '2026-12-02_batch17b/regression_details.csv'
    for row in from_csv(HERE.parent / source):
        if row['mode'] != 'improved':
            continue
        points.append(dict(id=f"17B-{row['sample']}", source='Batch 17B archived planning',
                           configuration='Baseline arm model, improved private planner, historical bins',
                           x_m=row['pickup_x_m'], y_m=row['pickup_y_m'], z_m=.050,
                           colour=row['colour'], planning_status={
                               'True': 'VALID_PICKUP_AND_CARRY', 'False': 'PLANNING_REJECTED'
                           }.get(row['success'], 'UNTESTED'), physical_sort='', evidence=source))
    for trial in trials:
        points.append(dict(id=f"19-{trial['trial']}", source='Batch 19 trial planning',
                           configuration='Frozen realistic profile, trial planning before motion',
                           x_m=trial['x_m'], y_m=trial['y_m'], z_m=trial['z_m'], colour=trial['colour'],
                           planning_status={'SUCCESS':'VALID_PICKUP_AND_CARRY','REJECTED':'PLANNING_REJECTED'}
                           .get(trial['planning_result'], 'UNTESTED'),
                           physical_sort=trial['physical_outcome'], evidence=trial['evidence']))
    radii, angles = (.140,.1475,.155), (50,73,97,120)
    for i, radius in enumerate(radii):
        for j, angle in enumerate(angles):
            n = i*len(angles)+j+1
            path = RUN/'workspace'/f'point_{n:02}.json'
            record = json.loads(path.read_text()) if path.exists() else {}
            points.append(dict(id=f'grid-{n:02}', source='Frozen profile private grid',
                               configuration='Frozen realistic profile, private plan-only, 6 candidates / 55 s',
                               x_m=radius*math.cos(math.radians(angle)),
                               y_m=radius*math.sin(math.radians(angle)), z_m=.05,
                               colour=('red','green','blue')[(i+j)%3],
                               planning_status=record.get('status','UNTESTED'),physical_sort='',
                               evidence=f'workspace/{path.name}' if record else ''))
    to_csv(ART/'workspace_feasibility.csv', points)
    names = ('Batch 17B archived planning', 'Batch 19 trial planning', 'Frozen profile private grid')
    symbols = {
        'VALID_PICKUP_AND_CARRY':('o',GREEN,'Valid pickup + carry'),
        'PLANNING_REJECTED':('x',RED,'Planning rejection'),
        'UNTESTED':('o',NEUTRAL,'Untested'),
    }
    fig, axes = plt.subplots(1,3,figsize=(12,4.2),layout='constrained',sharex=True,sharey=True)
    for ax,name in zip(axes,names):
        panel = [p for p in points if p['source']==name]
        for status,(marker,color,label) in symbols.items():
            group = [p for p in panel if p['planning_status']==status]
            if marker == 'x':
                style = dict(color=color)
            else:
                style = dict(edgecolors=color, facecolors='none' if status=='UNTESTED' else color)
            ax.scatter([float(p['x_m'])*1000 for p in group],
                       [float(p['y_m'])*1000 for p in group], marker=marker, s=44,
                       label=f'{label} ({len(group)})', **style)
        ax.set_title(name,fontsize=11)
        ax.set_xlabel('World X (mm)')
        ax.grid(alpha=.22)
        ax.legend(loc='lower center',bbox_to_anchor=(.5,-.42),frameon=False,fontsize=8)
    axes[0].set_ylabel('World Y (mm)')
    fig.suptitle('Pickup workspace feasibility by evidence source',fontweight='bold')
    save(fig,'workspace_feasibility')


def outcomes(summary):
    metrics = [
        ('Planning', 'planning_success'), ('Physical, all attempts', 'physical_success_all_attempts'),
        ('Physical, determinate only', 'physical_success_determinate'), ('Complete protocol', 'complete_protocol'),
        ('Uninterrupted protocol', 'uninterrupted_protocol'),
    ]
    rec = [summary[key] for _,key in metrics]
    fig,ax = plt.subplots(figsize=(8.1,3.65),layout='constrained')
    for i,item in enumerate(rec):
        if not item['total']:
            continue
        p = item['rate']*100
        lo,hi = (value*100 for value in item['wilson_95'])
        ax.errorbar(p,i,xerr=[[max(0,p-lo)],[max(0,hi-p)]],capsize=4,fmt='o',color=BLUE)
        ax.text(104,i,f"{item['n']}/{item['total']}",ha='left',va='center')
    ax.set(yticks=range(len(metrics)),yticklabels=[name for name,_ in metrics],
           xlim=(0,115),xticks=range(0,101,20),xlabel='Observed success and Wilson 95% interval (%)')
    ax.invert_yaxis()
    ax.grid(axis='x',alpha=.2)
    ax.set_title(f"Batch 19 reliability · {summary['attempted']} of {summary['scheduled']} scheduled attempts",loc='left')
    save(fig,'success_rates')


def timing():
    qualified = json.loads((B18/'results.json').read_text())
    data = [
        dict(stage='18B calibrated reference',wall_s=361.53,n=1,includes_preflight=True,
             evidence='../2026-12-04_batch18e/REPORT.md'),
        dict(stage='18E reference rollback',wall_s=221.90,n=1,includes_preflight=True,
             evidence='../2026-12-04_batch18e/REPORT.md'),
        dict(stage='18E frozen 1.0 green',wall_s=qualified['green-100']['qualification_wall_s'],n=1,
             includes_preflight=True,evidence='../2026-12-04_batch18e_continuation/results.json'),
    ]
    to_csv(ART/'development_cycle_times.csv',data)
    fig,(ax,bx)=plt.subplots(1,2,figsize=(10.2,3.9),layout='constrained')
    ax.barh(range(len(data)),[p['wall_s'] for p in data],color=[NEUTRAL,BLUE,GREEN])
    ax.set(yticks=range(len(data)),yticklabels=[p['stage'] for p in data],xlabel='Wall time including preflight (s)')
    ax.invert_yaxis()
    ax.set_title('Qualified green reference runs',loc='left')
    for i,p in enumerate(data):
        ax.text(p['wall_s']-7,i,f"{p['wall_s']:.1f}",va='center',ha='right',color='white')
    trials = [row for row in from_csv(ART/'trials.csv') if row['outcome']=='SUCCESS' and row['cycle_wall_s']]
    bx.bar([row['trial'] for row in trials],[float(row['cycle_wall_s']) for row in trials],color=BLUE)
    bx.axhline(180,color=RED,linestyle='--',label='180 s target')
    bx.set(xlabel='Successful Batch 19 trial',ylabel='Wall time through reset (s)')
    bx.set_title('Batch 19 completed cycles',loc='left')
    bx.legend(frameon=False)
    save(fig,'cycle_times')


def tuning():
    previous = json.loads((B18/'results.json').read_text())
    labels = ['Gain 0.1\nOriginal fault', 'Gain 0.2\nMatched retry']
    error = [.02007750716520683, previous['unloaded-100']['stages'][0]['peak_error_rad']]
    fig,ax=plt.subplots(figsize=(5.8,3.45),layout='constrained')
    bars = ax.bar(labels,error,color=[RED,GREEN],width=.55)
    ax.axhline(.020,color=NEUTRAL,linestyle='--',label='Tracking limit')
    ax.bar_label(bars,labels=[f'{value:.5f}' for value in error],padding=3)
    ax.set(ylim=(0,.024),ylabel='Peak absolute tracking error (rad)')
    ax.set_title('Matched unloaded joint-1 outbound trajectory',loc='left')
    ax.legend(frameon=False)
    save(fig,'controller_tracking')


def mass_actuators():
    source = HERE.parent / '2026-12-03_batch18a' / 'mass_budget.csv'
    links = from_csv(source)
    mass = [sum(float(link[key]) for link in links)
            for key in ('baseline_mass_kg','realistic_mass_kg')]
    fig,(ax,bx)=plt.subplots(1,2,figsize=(9,3.7),layout='constrained')
    bars = ax.bar(['Original model','Provisional model'],mass,color=[NEUTRAL,GREEN])
    ax.bar_label(bars,labels=[f'{value:.3f}' for value in mass],padding=3)
    ax.set(ylabel='Simulated model mass (kg)',ylim=(0,2.8))
    offset=.18
    old = (10.,10.,1.,1.,1.)
    new = (1.,1.,1.,.17,.17)
    bx.bar([i-offset for i in range(5)],old,width=2*offset,label='Original model',color=NEUTRAL)
    bx.bar([i+offset for i in range(5)],new,width=2*offset,label='Provisional profile',color=GREEN)
    bx.set(xticks=range(5),xticklabels=[f'J{i+1}' for i in range(5)],
           ylabel='Configured simulated effort ceiling (N·m)')
    bx.legend(frameon=False)
    save(fig,'mass_and_effort')


if __name__ == '__main__':
    trials = from_csv(ART/'trials.csv')
    summary = json.loads((ART/'summary.json').read_text())
    workspace(trials)
    outcomes(summary)
    timing()
    tuning()
    mass_actuators()
