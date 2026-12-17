#!/usr/bin/env python3
"""excavation_slab_plus: excavation_slab made 50 % wider, with its covered middle stacked into two stories and a wide
corridor cut into each side wall at mid-length, so the pit's outline seen from above is a '+'.

  Pit interior x [0, 15], y [5, 35], z [-10, 0] (excavation_slab: x [0, 10]); z = 0 apron all round; both ends open.
  Covered middle y [12, 28], wall to wall, two stories of 3.5 m clear height:
    story 1  floor z -10,   slab 1 z [-6.5, -6.2] on 9 columns (x 3.75 / 7.5 / 11.25, y 16 / 20 / 24),
             with excavation_slab's two staggered walls (y 15 from the left wall, y 25 from the right, 3.5 m gaps)
    story 2  floor = slab 1 top z -6.2, slab 2 z [-2.7, -2.4] on the same columns; no walls; people walk here
  Corridors (the arms of the '+'): x [-10, 0] and [15, 25], y [16, 24] (8 m wide, 10 m deep), both stories (slab 1 runs
  on into them), closed at the far end, roofed by earth from z -2.7 up to the apron, so from above only the pit is open
  and the corridors are reached only from under the slabs.
  Beside the corridors the model is solid earth (behind the walls), so the ground truth of a box around the '+' is right.
  Moving people (uav_simulator's obstaclePathPlugin, back and forth; names person<i>_0.5_0.5_1.8 for the fake detector;
  collision is only a thin foot plate, as in the other dynamic worlds: the depth camera sees them, the LiDAR does not):
  all on story 2.

excavation_slab_plus2x (--world excavation_slab_plus2x): the same pit with x and y doubled, depth and drone-sized parts
kept (story heights, slabs, 0.4 m columns, 3.5 m wall gaps). Pit interior x [0, 30], y [5, 65]; covered middle y [19, 51]
with 7 x 7 columns per story at the same spacing (x 3.75 ... 26.25, y 23 ... 47); staggered walls at y 25 and 45;
corridors x [-20, 0] and [30, 50], y [27, 43] (16 m wide, 20 m deep: their far half is past the 16 m LiDAR range from
the pit, so the drone has to go in to see it). 8 people on story 2: two across the '+', four along the pit, one loop in
each corridor. Takeoff at (15, 2).

  make_excavation_slab_plus.py [--world excavation_slab_plus|excavation_slab_plus2x] [--preview out.png]
writes models/<world>/{<world>.sdf, model.config} and worlds/<world>/<world>.world; --preview also draws a plan and a
section (needs matplotlib).
Run it in uav_simulator:  roslaunch uav_simulator start_world.launch world:=excavation_slab_plus/excavation_slab_plus.world
spawn_x:=7.5 spawn_y:=2   (excavation_slab_plus2x: spawn_x:=15 spawn_y:=2)
"""
import argparse
import os

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Each world's layout; main() makes one of them the module's globals before writing. Names:
#   W, Y0, Y1, FLOOR   pit interior x [0, W], y [Y0, Y1], floor z
#   T                  wall thickness
#   COVER              covered middle (y)
#   SLABS              slab 1, slab 2 (z bottom, top)
#   COLS_X, COLS_Y, COL  column centres and width
#   STAGGER            story-1 walls: y, x from, x to (3.5 m gaps)
#   CORR_Y, CORR_D     corridor y span, depth into the side
#   APRON              apron x, y extent
#   PEOPLE             (speed m/s, waypoints x, y on story 2 = slab 1 top). Walks avoid the columns by >= 1.6 m
LAYOUTS = {
    'excavation_slab_plus': dict(
        W=15.0, Y0=5.0, Y1=35.0, FLOOR=-10.0, T=0.5, COVER=(12.0, 28.0), SLABS=[(-6.5, -6.2), (-2.7, -2.4)],
        COLS_X=(3.75, 7.5, 11.25), COLS_Y=(16.0, 20.0, 24.0), COL=0.4,
        STAGGER=[(15.0, 0.0, 15.0 - 3.5), (25.0, 3.5, 15.0)], STAGGER_T=0.4,
        CORR_Y=(16.0, 24.0), CORR_D=10.0, APRON=(-20.0, 15.0 + 20.0, -5.0, 45.0), TAKEOFF=(7.5, 2.0),
        PEOPLE=[
            (0.5, [(-8.0, 18.0), (15.0 + 8.0, 18.0)]),      # across the '+': left corridor end to right corridor end
            (0.6, [(5.6, 13.0), (5.6, 27.0)]),              # along the pit between column rows
            (0.6, [(9.4, 27.0), (9.4, 13.0)]),
            (0.4, [(20.0, 17.0), (20.0, 23.0), (23.0, 23.0), (23.0, 17.0)]),   # in the right corridor
        ],
        WORLD_NAME='Excavation_Slab_Plus',
        DESCRIPTION="""\
    excavation_slab 50 % wider, two stories, '+' outline (scripts/make_excavation_slab_plus.py). Pit interior x [0, 15],
    y [5, 35], z [-10, 0], z = 0 apron, both ends open. Covered middle y [12, 28]: story 1 (floor -10, slab 1 [-6.5, -6.2],
    staggered walls at y 15 and 25) and story 2 (floor -6.2, slab 2 [-2.7, -2.4]), 9 columns each. Corridors x [-10, 0] and
    [15, 25], y [16, 24], both stories, roofed. People walk on story 2 (the world file). Takeoff at (7.5, 2)."""),
    'excavation_slab_plus2x': dict(
        W=30.0, Y0=5.0, Y1=65.0, FLOOR=-10.0, T=0.5, COVER=(19.0, 51.0), SLABS=[(-6.5, -6.2), (-2.7, -2.4)],
        COLS_X=tuple(3.75 * k for k in range(1, 8)), COLS_Y=tuple(23.0 + 4.0 * k for k in range(7)), COL=0.4,
        STAGGER=[(25.0, 0.0, 30.0 - 3.5), (45.0, 3.5, 30.0)], STAGGER_T=0.4,
        CORR_Y=(27.0, 43.0), CORR_D=20.0, APRON=(-40.0, 30.0 + 40.0, -10.0, 85.0), TAKEOFF=(15.0, 2.0),
        PEOPLE=[
            (0.5, [(-16.0, 33.0), (46.0, 33.0)]),           # across the '+', between column rows y 31 and 35
            (0.5, [(46.0, 37.0), (-16.0, 37.0)]),           # back across, between rows y 35 and 39
            (0.6, [(5.625, 21.0), (5.625, 49.0)]),          # along the pit, midway between column lines
            (0.6, [(13.125, 49.0), (13.125, 21.0)]),
            (0.6, [(16.875, 21.0), (16.875, 49.0)]),
            (0.6, [(24.375, 49.0), (24.375, 21.0)]),
            (0.4, [(40.0, 29.0), (40.0, 41.0), (46.0, 41.0), (46.0, 29.0)]),   # in the right corridor
            (0.4, [(-10.0, 41.0), (-10.0, 29.0), (-16.0, 29.0), (-16.0, 41.0)]),   # in the left corridor
        ],
        WORLD_NAME='Excavation_Slab_Plus2x',
        DESCRIPTION="""\
    excavation_slab_plus with x and y doubled (scripts/make_excavation_slab_plus.py --world excavation_slab_plus2x). Pit
    interior x [0, 30], y [5, 65], z [-10, 0], z = 0 apron, both ends open. Covered middle y [19, 51]: story 1 (floor -10,
    slab 1 [-6.5, -6.2], staggered walls at y 25 and 45) and story 2 (floor -6.2, slab 2 [-2.7, -2.4]), 49 columns each.
    Corridors x [-20, 0] and [30, 50], y [27, 43], both stories, roofed. 8 people on story 2. Takeoff at (15, 2)."""),
}


def use_layout(name):
    """Make world `name`'s layout the module's globals (the functions below read them)."""
    global NAME, Z2
    NAME = name
    globals().update(LAYOUTS[name])
    Z2 = SLABS[0][1]


use_layout('excavation_slab_plus')

GREY, DARK, BROWN, CONC = (0.5, 0.5, 0.5), (0.4, 0.4, 0.4), (0.45, 0.33, 0.22), (0.62, 0.6, 0.56)


def boxes():
    """(name, (x0, x1), (y0, y1), (z0, z1), colour) for every solid of the static model."""
    b = []
    def add(n, x, y, z, c=GREY): b.append((n, x, y, z, c))
    ga, gz = (-0.1, 0.0), (FLOOR - 0.1, FLOOR)
    ax0, ax1, ay0, ay1 = APRON
    # apron around the pit (overlaps the corridor roofs, fine for a static model)
    add('apron_left', (ax0, 0.0), (ay0, ay1), ga, DARK)
    add('apron_right', (W, ax1), (ay0, ay1), ga, DARK)
    add('apron_near', (0.0, W), (ay0, Y0), ga, DARK)
    add('apron_far', (0.0, W), (Y1, ay1), ga, DARK)
    # floors: pit and both corridors
    add('floor', (0.0, W), (Y0, Y1), gz)
    cy0, cy1 = CORR_Y
    for side, (x0, x1) in (('left', (-CORR_D, 0.0)), ('right', (W, W + CORR_D))):
        add('floor_corr_%s' % side, (x0, x1), CORR_Y, gz)
        add('roof_corr_%s' % side, (x0, x1), CORR_Y, (SLABS[1][0], 0.0), CONC)      # earth over the corridor
        add('slab1_corr_%s' % side, (x0, x1), CORR_Y, SLABS[0], CONC)
        add('wall_corr_%s_near' % side, (x0 - (T if side == 'left' else 0), x1 + (T if side == 'right' else 0)), (cy0 - T, cy0), (FLOOR, 0.0))
        add('wall_corr_%s_far' % side, (x0 - (T if side == 'left' else 0), x1 + (T if side == 'right' else 0)), (cy1, cy1 + T), (FLOOR, 0.0))
        ex = (x0 - T, x0) if side == 'left' else (x1, x1 + T)
        add('wall_corr_%s_end' % side, ex, CORR_Y, (FLOOR, 0.0))
    # unexcavated earth beside the corridors, behind the walls: hidden in the sim, but solid in the ground truth, so a
    # pit box around the whole '+' (pit_scorer's pit_min/pit_max) does not count it as space to explore
    for side, x in (('left', (-CORR_D - T, 0.0)), ('right', (W, W + CORR_D + T))):
        add('earth_%s_near' % side, x, (Y0 - T, cy0 - T), (FLOOR, 0.0), BROWN)
        add('earth_%s_far' % side, x, (cy1 + T, Y1 + T), (FLOOR, 0.0), BROWN)
    # pit walls: the side walls are open where the corridors start
    for side, x in (('left', (-T, 0.0)), ('right', (W, W + T))):
        add('wall_%s_near' % side, x, (Y0 - T, cy0), (FLOOR, 0.0))
        add('wall_%s_far' % side, x, (cy1, Y1 + T), (FLOOR, 0.0))
    add('wall_near', (-T, W + T), (Y0 - T, Y0), (FLOOR, 0.0))
    add('wall_far', (-T, W + T), (Y1, Y1 + T), (FLOOR, 0.0))
    # two stories: slabs on columns
    floors = [FLOOR, SLABS[0][1]]
    for s, (zb, zt) in enumerate(SLABS):
        add('slab%d' % (s + 1), (0.0, W), COVER, (zb, zt), CONC)
        for i, cx in enumerate(COLS_X):
            for j, cy in enumerate(COLS_Y):
                add('col%d_%d_%d' % (s + 1, i, j), (cx - COL / 2, cx + COL / 2), (cy - COL / 2, cy + COL / 2), (floors[s], zb), CONC)
    for k, (wy, x0, x1) in enumerate(STAGGER):
        add('stagger%d' % k, (x0, x1), (wy - STAGGER_T / 2, wy + STAGGER_T / 2), (FLOOR, SLABS[0][0]), BROWN)
    return b


def model_sdf(bs):
    out = ['<?xml version="1.0"?>', '<!-- written by scripts/make_excavation_slab_plus.py: edit that, not this -->',
           '<sdf version="1.7">', '  <model name="%s">' % NAME, '    <static>true</static>', '    <link name="excavation_link">',
           '      <inertial><mass>1.0</mass><inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-6</iyy><iyz>0</iyz><izz>1e-6</izz></inertia></inertial>']
    for n, (x0, x1), (y0, y1), (z0, z1), c in bs:
        pose = '%g %g %g 0 0 0' % ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
        size = '%g %g %g' % (x1 - x0, y1 - y0, z1 - z0)
        col = '%g %g %g 1.0' % c
        out += ['      <collision name="%s_collision"><pose>%s</pose><geometry><box><size>%s</size></box></geometry></collision>' % (n, pose, size),
                '      <visual name="%s_visual"><pose>%s</pose><geometry><box><size>%s</size></box></geometry>' % (n, pose, size),
                '        <material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>' % (col, col)]
    out += ['    </link>', '  </model>', '</sdf>', '']
    return '\n'.join(out)


def model_config():
    return """<?xml version="1.0"?>
<model>
  <name>%s</name>
  <version>1.0</version>
  <sdf version="1.7">%s.sdf</sdf>
  <description>
%s
  </description>
</model>
""" % (NAME, NAME, DESCRIPTION)


def person(i, speed, pts):
    wps = '\n'.join('          <waypoint>%g %g %g</waypoint>' % (x, y, Z2) for x, y in pts)
    x, y = pts[0]
    return """    <model name="person%d_0.5_0.5_1.8">
      <pose>%g %g %g 0 0 0</pose>
      <link name="link">
        <collision name="bottom"><pose>0 0 0.01 0 0 1.57</pose><geometry><box><size>0.35 0.75 0.02</size></box></geometry></collision>
        <visual name="visual"><pose>0 0 -0.02 0 0 1.57</pose><geometry><mesh><uri>model://person/meshes/walking.dae</uri></mesh></geometry></visual>
      </link>
      <plugin name="obstacle_motion" filename="libobstaclePathPlugin.so">
        <loop>0</loop>
        <velocity>%g</velocity>
        <angular_velocity>0.8</angular_velocity>
        <path>
%s
        </path>
      </plugin>
    </model>
""" % (i, x, y, Z2, speed, wps)


def world():
    ppl = ''.join(person(i + 1, v, pts) for i, (v, pts) in enumerate(PEOPLE))
    return """<?xml version="1.0" ?>
<!-- written by scripts/make_excavation_slab_plus.py: edit that, not this -->
<sdf version="1.7">
  <world name="%s">
    <include>
      <uri>model://sun</uri>
    </include>
    <include>
      <uri>model://%s</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>
%s  </world>
</sdf>
""" % (WORLD_NAME, NAME, ppl)


def preview(bs, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, (a, s) = plt.subplots(1, 2, figsize=(15, 7.5), gridspec_kw={'width_ratios': [1.15, 1]})
    # plan: the open pit (light), corridors (hatched: roofed), solids at story 1 and 2 levels
    a.add_patch(Rectangle((0, Y0), W, Y1 - Y0, fc='#dfe9f5', ec='k', lw=1.2, label='pit (open above)'))
    for x0 in (-CORR_D, W):
        a.add_patch(Rectangle((x0, CORR_Y[0]), CORR_D, CORR_Y[1] - CORR_Y[0], fc='#f3e6cf', ec='k', lw=1.2, hatch='//', label=None))
    a.add_patch(Rectangle((0, COVER[0]), W, COVER[1] - COVER[0], fc='none', ec='#555555', ls='--', lw=1.2))
    for n, (x0, x1), (y0, y1), z, c in bs:
        if n.startswith('col1') or n.startswith('stagger'):
            a.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=c, ec='k', lw=0.5))
    for i, (v, pts) in enumerate(PEOPLE):
        xs, ys = zip(*pts)
        a.plot(xs, ys, '-o', ms=3, lw=1.5, color='C3')                  # walked back and forth, not round
        a.annotate('p%d %.1f m/s' % (i + 1, v), pts[0], fontsize=8, color='C3', xytext=(3, 3), textcoords='offset points')
    a.plot(*TAKEOFF, 'k^', ms=9); a.annotate('takeoff', TAKEOFF, xytext=(6, -4), textcoords='offset points', fontsize=8)
    a.text(W / 2, COVER[1] + 0.4, 'covered y %g-%g (2 stories)' % COVER, ha='center', fontsize=8, color='#555555')
    a.text(-CORR_D / 2, CORR_Y[1] + 0.5, 'corridor (roofed)', ha='center', fontsize=8)
    a.text(W + CORR_D / 2, CORR_Y[1] + 0.5, 'corridor (roofed)', ha='center', fontsize=8)
    a.set_xlim(-CORR_D - 2, W + CORR_D + 2); a.set_ylim(0, Y1 + 3); a.set_aspect('equal'); a.grid(alpha=0.3)
    a.set_title('Plan (columns, story-1 walls brown; people on story 2, red)'); a.set_xlabel('x (m)'); a.set_ylabel('y (m)')
    # section through the corridors along person 1's walk (between column rows): x-z
    ycut = PEOPLE[0][1][0][1]
    yback = min(c for c in COLS_Y if c > ycut)
    for n, (x0, x1), (y0, y1), (z0, z1), c in bs:
        if y0 <= ycut <= y1 and not n.startswith('apron'):
            s.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, fc=c, ec='k', lw=0.4))
    for n, (x0, x1), (y0, y1), (z0, z1), c in bs:    # columns of the row behind the cut, lighter
        if n.startswith('col') and abs((y0 + y1) / 2 - yback) < 0.1:
            s.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, fc=c, ec='none', alpha=0.35))
    s.add_patch(Rectangle((-CORR_D - 4, -0.1), CORR_D + 4, 0.1, fc=DARK, ec='k', lw=0.4))
    s.add_patch(Rectangle((W, -0.1), CORR_D + 4, 0.1, fc=DARK, ec='k', lw=0.4))
    for zf, lab in ((FLOOR, 'story 1'), (Z2, 'story 2')):
        s.text(W / 2, zf + 1.6, lab, ha='center', fontsize=9)
    wx = [q[0] for q in PEOPLE[0][1]]
    s.plot([min(wx), max(wx)], [Z2 + 0.9] * 2, 'C3--', lw=1); s.text(min(wx), Z2 + 1.05, 'p1 walk', color='C3', fontsize=8)
    s.set_xlim(-CORR_D - 2, W + CORR_D + 2); s.set_ylim(FLOOR - 1, 2); s.set_aspect('equal'); s.grid(alpha=0.3)
    s.set_title('Section at y = %g (through both corridors)' % ycut); s.set_xlabel('x (m)'); s.set_ylabel('z (m)')
    fig.tight_layout(); fig.savefig(path, dpi=110)
    print('preview', path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', choices=sorted(LAYOUTS), default='excavation_slab_plus')
    ap.add_argument('--preview', help='also draw a plan and a section into this PNG')
    a = ap.parse_args()
    use_layout(a.world)
    bs = boxes()
    md, wd = os.path.join(HERE, 'models', NAME), os.path.join(HERE, 'worlds', NAME)
    os.makedirs(md, exist_ok=True); os.makedirs(wd, exist_ok=True)
    open(os.path.join(md, NAME + '.sdf'), 'w').write(model_sdf(bs))
    open(os.path.join(md, 'model.config'), 'w').write(model_config())
    open(os.path.join(wd, NAME + '.world'), 'w').write(world())
    print('%d boxes, %d people -> %s, %s' % (len(bs), len(PEOPLE), md, wd))
    if a.preview:
        preview(bs, a.preview)


if __name__ == '__main__':
    main()
