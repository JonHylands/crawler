"""What happened in a sim run: a summary, and a drawing (SVG) of the course and the path."""

import math


def summary(sim, controller):
    course = sim.course
    brain = controller.brain
    result = controller.finished_result
    mission = None
    if controller.last_record:
        mission = controller.last_record.get('mission')
    s = {
        'sim_time': round(sim.clock(), 1),
        'result': str(result) if result else 'not finished',
        'mission': mission,
        'cones': {c['name']: ('knocked' if c['knocked'] else 'touched' if c['touched'] else '-') for c in course.cones},
        'bumps': sim.physics.bumps,
        'knocks': sim.physics.knocks,
        'gps_jumps': sim.gps.jumps,
        'urc_telemetry_packets': len(sim.urc.telemetry()) if sim.urc else None,
        'urc_problems': (sim.urc.problems[:5] if sim.urc else []) + controller.packet_problems[:5],
        'bus_failures': sim.platform.bus_failures,
        'firmware': sim.firmware.printed[-6:],
    }
    if brain is not None:
        s['estimator'] = brain.estimator.summary()
        s['world'] = brain.world.summary()
        s['objectives'] = brain.mission.summary()['objectives']
        s['position_error_m'] = round(math.hypot(brain.snapshot.pose.x - sim.physics.x,
                                                 brain.snapshot.pose.y - sim.physics.y), 2)
    return s


def write_svg(path, sim, controller, scale=14):
    w = sim.world
    xs = [p[1] for p in sim.path] + [c[0] for c in w['cones']] + [t[0] for t in w['trees']] + [0]
    ys = [p[2] for p in sim.path] + [c[1] for c in w['cones']] + [t[1] for t in w['trees']] + [0]
    for x1, y1, x2, y2 in w['walls']:
        xs += [x1, x2]
        ys += [y1, y2]
    x0, x1_, y0, y1_ = min(xs) - 4, max(xs) + 4, min(ys) - 4, max(ys) + 4
    width, height = (x1_ - x0) * scale, (y1_ - y0) * scale

    def px(x, y):
        return round((x - x0) * scale, 1), round((y1_ - y) * scale, 1)

    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="{:.0f}" height="{:.0f}" viewBox="0 0 {:.0f} {:.0f}" '
           'font-family="sans-serif" font-size="12">'.format(width, height + 30, width, height + 30),
           '<rect width="100%" height="100%" fill="#f4f1e8"/>']
    for gx in range(int(x0), int(x1_) + 1, 5):
        a, b = px(gx, y0), px(gx, y1_)
        out.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#e2ddd0"/>'.format(a[0], a[1], b[0], b[1]))
    for gy in range(int(y0), int(y1_) + 1, 5):
        a, b = px(x0, gy), px(x1_, gy)
        out.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#e2ddd0"/>'.format(a[0], a[1], b[0], b[1]))
    for x, y, r in w['rough']:
        c = px(x, y)
        out.append('<circle cx="{}" cy="{}" r="{}" fill="#c9b48a" opacity="0.6"/>'.format(c[0], c[1], r * scale))
    for x, y, r in w['trees']:
        c = px(x, y)
        out.append('<circle cx="{}" cy="{}" r="{}" fill="#4f7d4a"/>'.format(c[0], c[1], r * scale))
    for x1, y1, x2, y2 in w['walls']:
        a, b = px(x1, y1), px(x2, y2)
        out.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#3d5c39" stroke-width="5"/>'.format(a[0], a[1], b[0], b[1]))
    for x, y in w['decoys']:
        c = px(x, y)
        out.append('<rect x="{}" y="{}" width="8" height="8" fill="#e8a33c"/>'.format(c[0] - 4, c[1] - 4))
    if controller.brain is not None:
        for o in controller.brain.mission.objectives:
            c = px(o.x, o.y)
            out.append('<circle cx="{}" cy="{}" r="5" fill="none" stroke="#888" stroke-dasharray="2,2"/>'.format(*c))
    for cone in sim.course.cones:
        c = px(cone['x'], cone['y'])
        colour = '#999' if cone['knocked'] else '#2e7d32' if cone['touched'] else '#ef6c00'
        out.append('<polygon points="{},{} {},{} {},{}" fill="{}"/>'.format(c[0], c[1] - 8, c[0] - 6, c[1] + 5,
                                                                          c[0] + 6, c[1] + 5, colour))
        out.append('<text x="{}" y="{}">{}</text>'.format(c[0] + 8, c[1] - 6, cone['name']))
    if sim.path:
        points = ' '.join('{},{}'.format(*px(x, y)) for _, x, y in sim.path[::2])
        out.append('<polyline points="{}" fill="none" stroke="#1565c0" stroke-width="2"/>'.format(points))
    s = summary(sim, controller)
    out.append('<text x="8" y="{}">{} | {} s | bumps {} | knocks {}</text>'.format(
        height + 20, s['result'], s['sim_time'], s['bumps'], s['knocks']))
    out.append('</svg>')
    with open(path, 'w') as f:
        f.write('\n'.join(out))
