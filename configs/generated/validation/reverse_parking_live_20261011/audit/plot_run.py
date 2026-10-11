import csv
import math
import sys
from pathlib import Path
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

folder = Path(sys.argv[1])
report = yaml.safe_load((folder/'result.yaml').read_text())
grid = yaml.safe_load((folder/'collision_map.yaml').read_text())
reference = yaml.safe_load((folder/'path.yaml').read_text())
with (folder/'telemetry.csv').open() as stream:
    rows = list(csv.DictReader(stream))
data = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != 'phase'}
t = data['time_s']-data['time_s'][0]
fig = plt.figure(figsize=(14, 10), layout='constrained')
axes = fig.subplot_mosaic([['map', 'speed'], ['map', 'gear']])
ax = axes['map']
for x, y, yaw, hx, hy in grid['boxes']:
    c, s = math.cos(yaw), math.sin(yaw)
    ax.add_patch(Polygon([(x+a*c-b*s, y+a*s+b*c) for a,b in
                         [(-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy)]], color='.75'))
path = np.array(reference['path'])
ax.plot(path[:,0], path[:,1], '--', color='.25', linewidth=1., label='Hybrid A* reference')
for direction, color, label in [(1, '#167dcb', 'Measured forward'), (-1, '#e05d1b', 'Measured reverse')]:
    mask = data['actual_gear'] == direction
    ax.scatter(data['x'][mask], data['y'][mask], s=2, color=color, label=label)
for index, cusp in enumerate(report['cusps'], 1):
    x, y, _ = cusp['pose']
    ax.plot(x, y, 'o', color='#783daa')
    ax.annotate(f'C{index}', (x,y), xytext=(7,6), textcoords='offset points')
ax.set(xlabel='ROS map x (m)', ylabel='ROS map y (m)', xlim=(-94,-51), ylim=(52,76), aspect='equal')
ax.legend(fontsize=9);ax.grid(alpha=.25)
axes['speed'].plot(t, data['signed_speed_mps'], label='Measured signed velocity')
axes['speed'].plot(t, data['target_signed_speed_mps'], '--', alpha=.7, label='Target signed velocity')
axes['speed'].axhspan(-.08,.08,color='green',alpha=.1,label='Shift standstill band')
axes['speed'].set(ylabel='Velocity (m/s)', xlabel='Simulation time from first sample (s)')
axes['speed'].legend(fontsize=8);axes['speed'].grid(alpha=.25)
axes['gear'].step(t,data['actual_gear'],where='post',label='Actual gear')
axes['gear'].step(t,data['requested_gear'],where='post',linestyle='--',label='Requested gear')
axes['gear'].plot(t,data['brake'],alpha=.45,label='Brake command')
axes['gear'].set(xlabel='Simulation time from first sample (s)',ylabel='Gear / brake',yticks=[-1,0,1])
axes['gear'].legend(fontsize=8);axes['gear'].grid(alpha=.25)
for event in report['actual_gear_transitions']:
    for name in ('speed','gear'):
        axes[name].axvline(event['time_s']-data['time_s'][0],color='#783daa',alpha=.4,linewidth=.8)
fig.suptitle(f"{folder.name}: {report['PARKING_DRIVE']} | collision {report['collision_count']} | "
             f"position {report['PARKING_FINAL_POSITION_ERROR']:.3f} m | yaw {report['PARKING_FINAL_YAW_ERROR']:.3f} deg | "
             f"clearance {report['minimum_clearance_m']:.3f} m")
target = Path(sys.argv[2])
if target.exists():
    raise FileExistsError(target)
fig.savefig(target, dpi=160)
