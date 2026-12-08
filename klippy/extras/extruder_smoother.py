# Extruder smoothers to synchronize extruder pressure advance with input shaping
#
# Copyright (C) 2023-2024  Dmitry Butyugin <dmbutyugin@google.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# From the advanced-features branch of Dmitry Butyugin's Klipper fork.
# For an input shaper (or smoother) this fits a polynomial smoother for
# the extruder whose velocity profile matches the velocity of the shaped
# toolhead motion around the first resonance of the shaper, so the
# extrusion rate stays in step with the shaped motion.
import collections, importlib, math, re
from . import shaper_defs

ExtruderSmootherCfg = collections.namedtuple(
        'ExtruderSmootherCfg', ('order'))

TEST_FREQ_STEP = 0.01

EXTRUDER_SMOOTHERS = {
        'default' : ExtruderSmootherCfg(-1),
        'zv' : ExtruderSmootherCfg(5),
        'mzv' : ExtruderSmootherCfg(7),
        'zvd' : ExtruderSmootherCfg(9),
        'ei' : ExtruderSmootherCfg(9),
        '2hump_ei' : ExtruderSmootherCfg(11),
        '3hump_ei' : ExtruderSmootherCfg(11),
        'smooth_zv' : ExtruderSmootherCfg(7),
        'smooth_mzv' : ExtruderSmootherCfg(9),
        'smooth_ei' : ExtruderSmootherCfg(9),
        'smooth_zvd_ei' : ExtruderSmootherCfg(11),
        'smooth_2hump_ei' : ExtruderSmootherCfg(11),
        'smooth_si' : ExtruderSmootherCfg(11),
}

def _step_response(np, t, omega, damping_ratio):
    t = np.maximum(t, 0.)
    omega = np.swapaxes(np.array(omega, ndmin=2), 0, 1)
    damping = damping_ratio * omega
    omega_d = omega * math.sqrt(1. - damping_ratio**2)
    phase = math.acos(damping_ratio)
    return (1. - np.exp((-damping * t))
               * np.sin((omega_d * t) + phase) * (1. / math.sin(phase)))

def _step_response_min_velocity(damping_ratio):
    d2 = damping_ratio * damping_ratio
    d_r = damping_ratio / math.sqrt(1. - d2)
    # Analytical formula for the minimum was obtained using Maxima system
    t = .5 * math.atan2(2. * d2, (2. * d2 - 1.) * d_r) + math.pi
    phase = math.acos(damping_ratio)
    v = math.exp(-d_r * t) * (d_r * math.sin(t + phase) - math.cos(t + phase))
    return v

def _calc_shaper_velocities(np, shaper, test_damping_ratio, test_freqs):
    A, T = np.asarray(shaper[0]), np.asarray(shaper[1])
    inv_D = 1. / A.sum()
    n = len(T)
    t_s = T[-1] - T[0]
    hst = t_s * 0.5

    test_freqs = np.asarray(test_freqs)
    t_start = -hst
    t_end = t_s + np.maximum(2. / test_freqs.min(), t_s)
    n_t = 1000
    unity_range = np.linspace(0., 1., n_t)
    time = (t_end - t_start) * unity_range + t_start
    dt = (time[-1] - time[0]) / n_t

    omega = 2. * math.pi * test_freqs

    response = np.zeros(shape=(omega.shape[0], time.shape[-1]))
    for i in range(n):
        s_r = _step_response(np, time - T[i] + hst, omega, test_damping_ratio)
        response += A[i] * s_r
    response *= inv_D
    velocity = (response[:,1:] - response[:,:-1]) / dt
    return time[:-1], velocity

def _calc_smoother_velocities(np, smoother, test_damping_ratio, test_freqs):
    C, t_sm = smoother[0], smoother[1]
    hst = t_sm * 0.5

    test_freqs = np.asarray(test_freqs)
    t_start = -t_sm
    t_end = hst + np.maximum(1.5 / test_freqs.min(), 2.0 * t_sm)
    n_t = 1000
    unity_range = np.linspace(0., 1., n_t)
    time = (t_end - t_start) * unity_range + t_start
    dt = (time[-1] - time[0]) / n_t
    tau = np.copy(time)
    tau[time < -hst] = 0.
    tau[time > hst] = 0.

    w = np.zeros(shape=tau.shape)
    for c in C[::-1]:
        w = w * tau + c
    w[time < -hst] = 0.
    w[time > hst] = 0.
    norms = (w * dt).sum(axis=-1)

    omega = 2. * math.pi * test_freqs

    w_ind = (time >= -hst) & (time < hst)
    wl = np.count_nonzero(w_ind)

    def get_windows(m, wl):
        nrows = m.shape[-1] - wl + 1
        n = m.strides[-1]
        return np.lib.stride_tricks.as_strided(m, shape=(m.shape[0], nrows, wl),
                                               strides=(m.strides[0], n, n))

    s_r = _step_response(np, time, omega, test_damping_ratio)
    w_dt = w[w_ind] * ((1. / norms) * dt)
    response = np.einsum("ijk,k->ij", get_windows(s_r, wl), w_dt[::-1])
    velocity = (response[:,1:] - response[:,:-1]) / dt
    return time[time >= -hst][:velocity.shape[1]], velocity

def _calc_extruder_smoother(np, shaper_name, t, velocities, n, t_sm):
    zero_derivatives = shaper_name.startswith('smooth_')
    if n <= 3:
        return [1.5, 0, -6.]
    if n <= 5 and zero_derivatives:
        return [15. / 8., 0., -15., 0., 30.]
    m = velocities.shape[0]

    t_offs = 0.5 * (t[-1] + t[0])
    t_i = np.zeros(shape=(t.shape[0], n))
    inv_t_sm = 1. / t_sm
    t_i[:, 0] = inv_t_sm
    for i in range(1, n):
        t_i[:, i] = t_i[:, i-1] * (t-t_offs) * inv_t_sm
    w = 1. - np.abs(2. * (t-t_offs) / t_sm)**2

    rhs = velocities.flat * np.tile(w, m)
    A = np.tile(t_i, (m, 1))
    Aw = np.tile(t_i * w[:,np.newaxis], (m, 1))

    B = np.matmul(A.T, Aw)
    f = np.matmul(A.T, rhs)

    B[0, :] = 0.
    for i in range(0, n, 2):
        B[0, i] = 1. / ((i+1) * 2**i)
    f[0] = 1.
    B[1, :] = np.power(-0.5, np.arange(n))
    B[2, :] = np.power(0.5, np.arange(n))
    f[1] = f[2] = 0.
    if zero_derivatives:
        B[3, :] = np.power(-0.5, np.arange(n)) * np.arange(n)
        B[4, :] = np.power(0.5, np.arange(n)) * np.arange(n)
        f[3] = f[4] = 0.
    C = np.linalg.solve(B, f)
    return C

def _get_first_pole(np, damping_ratio, t, velocities, test_freqs):
    min_v = -_step_response_min_velocity(damping_ratio)
    max_vib = -velocities.min(axis=-1) / (2. * math.pi * min_v * test_freqs)
    first_pole_ind = np.argmax(max_vib[1:] - max_vib[:-1] > 0.)
    pole_lthr = np.maximum(max_vib[first_pole_ind] * 1.1, 0.04)
    all_inds = np.arange(max_vib.shape[0])
    pole_lind = np.where((max_vib < pole_lthr) & (all_inds <= first_pole_ind))
    pole_rthr = (pole_lthr + max_vib[first_pole_ind] * 2.) / 3.
    max_rend = first_pole_ind + (first_pole_ind - pole_lind[0][0] + 1) / 2
    pole_rind = np.where((max_vib < pole_rthr) &
                         (all_inds > first_pole_ind) & (all_inds <= max_rend))
    return np.concatenate([pole_lind, pole_rind], axis=None)

# Return (C, t_sm) of the extruder smoother for the given shaper type,
# where smooth_time is the duration of that shaper (or smoother)
def get_extruder_smoother(shaper_name, smooth_time, damping_ratio,
                          normalize_coeffs=True, error=Exception):
    try:
        np = importlib.import_module('numpy')
    except ImportError:
        raise error(
                "Failed to import `numpy` module, which synchronizing the"
                " extruder with input shaping requires; make sure it was"
                " installed via `~/klippy-env/bin/pip install` (refer to"
                " docs/Measuring_Resonances.md for more details).")
    shaper_name = shaper_name.lower()
    m = re.match(r"(\w+)\s*\((.*)\)$", shaper_name)
    base_name = m.group(1) if m else shaper_name
    smoother_cfg = EXTRUDER_SMOOTHERS.get(
            base_name, EXTRUDER_SMOOTHERS['default'])
    test_freq_bins = np.arange(.2, 2., TEST_FREQ_STEP)
    n = smoother_cfg.order
    smoother_def = shaper_defs.get_smoother_cfg(base_name)
    if smoother_def is not None:
        C, t_sm = smoother_def.init_func(1.0, damping_ratio)
        if n < 0:
            n = len(C)
        t, velocities = _calc_smoother_velocities(
                np, (C, t_sm), damping_ratio, test_freq_bins)
    else:
        A, T = shaper_defs.init_shaper(shaper_name, 1.0, damping_ratio,
                                       error=error)
        if n < 0:
            n = 2 * len(A) + 1
        t_sm = T[-1] - T[0]
        t, velocities = _calc_shaper_velocities(
                np, (A, T), damping_ratio, test_freq_bins)
    ind = _get_first_pole(np, damping_ratio, t, velocities, test_freq_bins)
    mean_velocity = velocities[ind].mean(axis=0)
    t_thr = min(np.argmax(t > 0.5 * t_sm),
                np.argmax(mean_velocity[t > 0.] < mean_velocity.max() * 0.01)
                + np.argmax(t > 0.))
    t_s = t_sm if t[t_thr] > 0.5 * t_sm else t[t_thr-1] + 0.5 * t_sm
    t = t[:t_thr]
    velocities = velocities[ind,:t_thr]
    C_e = _calc_extruder_smoother(np, base_name, t, velocities, n, t_s)
    return shaper_defs.init_smoother([float(c) for c in C_e[::-1]],
                                     smooth_time * t_s / t_sm,
                                     normalize_coeffs)
