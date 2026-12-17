"""Navigation modes (TRON Control 1.6.3): "normal" and "tight" (szűk mód).

Pure data + helpers, no ROS import: used by tron_mode.py (move_base dynamic_reconfigure),
tron_guard.py (its own limits) and the tests.

normal = the 1.6.2 values: >= ~0.10 m between the real body and anything, the planner keeps
         well away from obstacles (inflation 0.70 m).
tight  = for corridors and slaloms: the footprint (itself 6-8 cm larger than the real body on the
         sides) + 0.03 m -> >= ~0.08 m real gap; the cost around obstacles falls off quickly, so the
         planner can go through gaps of ~0.8 m; turning a little slower. (0.02 m touched the
         footprint in the 1.6.3 slalom sim.) Forward speed cannot go
         lower: TRON1 does not move below ~0.3 m/s.
"""

# One entry per mode. Top-level keys are move_base settings (applied by tron_mode.py):
#   padding             footprint padding of both costmaps (m)
#   inflation_radius    how far around an obstacle the cost spreads (m)
#   cost_scaling_factor how fast that cost falls off (bigger = narrower "keep away" zone)
#   occdist_scale       DWA weight for staying away from obstacles
#   max_vel_theta       DWA maximum turn rate (rad/s)
# "guard" holds tron_guard limits (margin, front reach / band, arc look-ahead), see tron_guard.py.
MODES = {
    'normal': {
        'padding': 0.05,
        'inflation_radius': 0.70,
        'cost_scaling_factor': 3.0,
        'occdist_scale': 0.1,
        'max_vel_theta': 0.5,
        'guard': {'margin': 0.04, 'front_reach': 0.80, 'front_band': 0.04, 'arc_s': 1.4},
    },
    'tight': {
        'padding': 0.03,
        'inflation_radius': 0.55,
        'cost_scaling_factor': 5.0,
        'occdist_scale': 0.07,
        'max_vel_theta': 0.4,
        'guard': {'margin': 0.03, 'front_reach': 0.65, 'front_band': 0.03, 'arc_s': 1.1},
    },
}
# Display names used by the GUI (Hungarian; the English UI uses its own translation table).
NAMES = {'normal': 'Normál', 'tight': 'Szűk'}


def check(mode):
    """Return mode unchanged if it is known ("normal" or "tight"), otherwise raise ValueError."""
    if mode not in MODES:
        raise ValueError('unknown navigation mode: %r (normal | tight)' % (mode,))
    return mode


def guard_params(mode):
    """Guard limits for `mode` as a fresh dict (tron_guard sets them as attributes on itself)."""
    return dict(MODES[check(mode)]['guard'])


def reconfigure_targets(mode, ns='/move_base'):
    """[(dynamic_reconfigure server, {param: value})] that switch move_base to `mode`."""
    m = MODES[check(mode)]
    infl = {'inflation_radius': m['inflation_radius'], 'cost_scaling_factor': m['cost_scaling_factor']}
    return [
        (ns + '/local_costmap', {'footprint_padding': m['padding']}),
        (ns + '/global_costmap', {'footprint_padding': m['padding']}),
        (ns + '/local_costmap/inflation_layer', dict(infl)),
        (ns + '/global_costmap/inflation_layer', dict(infl)),
        (ns + '/DWAPlannerROS', {'occdist_scale': m['occdist_scale'], 'max_vel_theta': m['max_vel_theta']}),
    ]


def min_gap_to_real_body(mode, footprint_half_width=0.28, real_half_width=0.22):
    """Smallest side gap between the real body and an obstacle the guard still lets pass (m)."""
    return round(footprint_half_width + MODES[check(mode)]['guard']['margin'] - real_half_width, 3)
