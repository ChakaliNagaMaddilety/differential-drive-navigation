import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, Rectangle
from .world import MAPS, WIDTH, HEIGHT, START, GOAL
from .drive import TRACK, RADIUS
from .sensor import scan
from .controller import DT


def render(case, path, frames, output=None):
    fig, ax = plt.subplots(figsize=(11, 7.5))
    fig.subplots_adjust(top=.86, bottom=.16)
    ink, teal, orange = '#19324a', '#007c79', '#de521f'
    fig.text(.125, .935, ['Open corridor', 'Obstacle field', 'Slalom'][case-1],
             fontsize=20, weight='bold', color=ink)
    label = fig.text(.125, .885, '', family='monospace', color=ink, fontsize=11)
    ax.set(xlim=(0, WIDTH), ylim=(0, HEIGHT), aspect='equal',
           xlabel='East (m)', ylabel='North (m)', xticks=range(WIDTH+1))
    ax.set_axisbelow(True)
    ax.grid(color='#e2eaf0')
    for x, y, r in MAPS[case]:
        ax.add_patch(Circle((x, y), r, color=ink))
    ax.scatter(*START, marker='s', s=95, color=teal, label='Start')
    ax.scatter(*GOAL, s=900, facecolors='none', edgecolors=orange, label='Goal')
    trail, = ax.plot([], [], color=teal, lw=5, label='Driven')
    ax.plot(*zip(*path), '--', lw=1.7, color='#fac04b', label='A* route')
    rays = LineCollection([], colors='#69b9d0', alpha=.6, label='Range')
    ax.add_collection(rays)
    hits = ax.scatter([], [], s=11, color=orange, label='Return')
    body = Circle(START, RADIUS, color=orange, zorder=5)
    ax.add_patch(body)
    wheels = [Rectangle(START, .16, .06, color='black', zorder=6,
                        rotation_point='center') for _ in range(2)]
    for wheel in wheels:
        ax.add_patch(wheel)
    head, = ax.plot([], [], color='white', lw=2, zorder=7)
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.12), ncol=6, frameon=False)
    points = np.array([f.pose.xy for f in frames])

    def draw(i):
        f = frames[i]
        p = f.pose
        directions, ranges, ids = scan(p, MAPS[case])
        ends = p.xy + directions*ranges[:, None]
        rays.set_segments(np.stack([np.broadcast_to(p.xy, ends.shape), ends], axis=1))
        hits.set_offsets(ends[ids != -1])
        body.center = p.xy
        for wheel, side in zip(wheels, (-1, 1)):
            center = p.xy + side*TRACK/2*np.array([-np.sin(p.theta), np.cos(p.theta)])
            wheel.set_xy(center-[.08, .03])
            wheel.angle = np.degrees(p.theta)
        head.set_data(*np.array([p.xy, p.xy+directions[0]*.21]).T)
        trail.set_data(*points[:i+1].T)
        label.set_text(f'MAP 0{case}   {i*DT:5.1f} s   {f.status:8}   {f.v:.2f} m/s   '
                       f'{f.w:+.2f} rad/s   {np.degrees(p.theta):+.1f}°')

    if output:
        draw(len(frames)-1)
        fig.savefig(output, dpi=140)
        plt.close(fig)
    else:
        animation = FuncAnimation(fig, draw, frames=len(frames), interval=DT*1000,
                                  repeat=False)
        plt.show()
        return animation
