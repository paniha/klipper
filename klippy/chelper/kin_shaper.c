// Kinematic input shapers to minimize motion vibrations in XY plane
//
// Copyright (C) 2019-2020  Kevin O'Connor <kevin@koconnor.net>
// Copyright (C) 2020-2025  Dmitry Butyugin <dmbutyugin@google.com>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // sqrt, exp
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "integrate.h" // struct smoother
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // struct move


/****************************************************************
 * Shaper initialization
 ****************************************************************/

static const int KIN_FLAGS[3] = { AF_X, AF_Y, AF_Z };

struct shaper_pulses {
    int num_pulses, p_ind;
    struct {
        double t, a;
    } pulses[10];
};

// Shift pulses around 'mid-point' t=0 so that the input shaper is an identity
// transformation for constant-speed motion (i.e. input_shaper(v * T) = v * T)
static void
shift_pulses(struct shaper_pulses *sp)
{
    int i;
    double ts = 0.;
    for (i = 0; i < sp->num_pulses; ++i)
        ts += sp->pulses[i].a * sp->pulses[i].t;
    for (i = 0; i < sp->num_pulses; ++i)
        sp->pulses[i].t -= ts;
    // Find the first pulse with positive time
    for (i = 0; i < sp->num_pulses; ++i)
        if (sp->pulses[i].t > 0) break;
    sp->p_ind = i;
}

static int
init_shaper(int n, double a[], double t[], struct shaper_pulses *sp)
{
    if (n < 0 || n > ARRAY_SIZE(sp->pulses)) {
        sp->num_pulses = 0;
        return -1;
    }
    int i;
    // Check that pulses go in pulse time increasing order
    for (i = 1; i < n; ++i)
        if (t[i-1] >= t[i])
            return -1;
    double sum_a = 0.;
    for (i = 0; i < n; ++i)
        sum_a += a[i];
    double inv_a = 1. / sum_a;
    // Reverse pulses vs their traditional definition
    for (i = 0; i < n; ++i) {
        sp->pulses[n-i-1].a = a[i] * inv_a;
        sp->pulses[n-i-1].t = -t[i];
    }
    sp->num_pulses = n;
    shift_pulses(sp);
    return 0;
}


/****************************************************************
 * Generic position calculation via shaper convolution
 ****************************************************************/

static inline double
get_axis_position(struct move *m, int axis, double move_time)
{
    double axis_r = m->axes_r.axis[axis - 'x'];
    double start_pos = m->start_pos.axis[axis - 'x'];
    double move_dist = move_get_distance(m, move_time);
    return start_pos + axis_r * move_dist;
}

// Calculate the position from the convolution of the shaper with input signal
static inline double
calc_position(struct move *m, int axis, double move_time
              , struct shaper_pulses *sp)
{
    double res = 0.;
    int num_pulses = sp->num_pulses, i;
    struct move *prev = m;
    double t = move_time;
    for (i = sp->p_ind - 1; i >= 0; --i) {
        t += sp->pulses[i].t;
        while (likely(t < 0.)) {
            prev = list_prev_entry(prev, node);
            t += prev->move_t;
        }
        res += sp->pulses[i].a * get_axis_position(prev, axis, t);
        t -= sp->pulses[i].t;
    }
    t = move_time;
    for (i = sp->p_ind; i < num_pulses; ++i) {
        t += sp->pulses[i].t;
        while (likely(t > m->move_t)) {
            t -= m->move_t;
            m = list_next_entry(m, node);
        }
        res += sp->pulses[i].a * get_axis_position(m, axis, t);
        t -= sp->pulses[i].t;
    }
    return res;
}


/****************************************************************
 * Generic position calculation via smoother integration
 ****************************************************************/

// Calculate the definitive integral over a range of moves
static double
range_integrate(const struct move *m, int axis, double move_time
                , const struct smoother *sm)
{
    move_time += sm->t_offs;
    while (unlikely(move_time < 0.)) {
        m = list_prev_entry(m, node);
        move_time += m->move_t;
    }
    while (unlikely(move_time > m->move_t)) {
        move_time -= m->move_t;
        m = list_next_entry(m, node);
    }
    // Calculate integral for the current move
    double start = move_time - sm->hst, end = move_time + sm->hst;
    double t0 = move_time;
    if (unlikely(start >= 0. && end <= m->move_t))
        return integrate_move(m, axis, m->start_pos.axis[axis - 'x'],
                              t0, &sm->pm_diff, NULL);
    smoother_antiderivatives left =
        likely(start < 0.) ? calc_antiderivatives(sm, t0) : sm->p_hst;
    smoother_antiderivatives right =
        likely(end > m->move_t) ? calc_antiderivatives(sm, t0 - m->move_t)
                                : sm->m_hst;
    smoother_antiderivatives diff = diff_antiderivatives(&right, &left);
    double res = integrate_move(m, axis, m->start_pos.axis[axis - 'x'],
                                t0, &diff, NULL);
    // Integrate over previous moves
    const struct move *prev = m;
    while (likely(start < 0.)) {
        prev = list_prev_entry(prev, node);
        start += prev->move_t;
        t0 += prev->move_t;
        smoother_antiderivatives r = left;
        left = likely(start < 0.) ? calc_antiderivatives(sm, t0)
                                  : sm->p_hst;
        diff = diff_antiderivatives(&r, &left);
        res += integrate_move(prev, axis, prev->start_pos.axis[axis - 'x'],
                              t0, &diff, NULL);
    }
    // Integrate over future moves
    t0 = move_time;
    while (likely(end > m->move_t)) {
        end -= m->move_t;
        t0 -= m->move_t;
        m = list_next_entry(m, node);
        smoother_antiderivatives l = right;
        right = likely(end > m->move_t) ? calc_antiderivatives(sm,
                                                               t0 - m->move_t)
                                        : sm->m_hst;
        diff = diff_antiderivatives(&right, &l);
        res += integrate_move(m, axis, m->start_pos.axis[axis - 'x'],
                              t0, &diff, NULL);
    }
    return res;
}


/****************************************************************
 * Kinematics-related shaper code
 ****************************************************************/

#define DUMMY_T 500.0

struct input_shaper {
    struct stepper_kinematics sk;
    struct stepper_kinematics *orig_sk;
    struct move m;
    struct shaper_pulses sp[3];
    struct smoother sm[3];
};

// Position of one axis: a discrete shaper, or else a smoother
static inline double
shaped_position(struct input_shaper *is, struct move *m, int axis
                , double move_time)
{
    int i = axis - 'x';
    if (is->sp[i].num_pulses)
        return calc_position(m, axis, move_time, &is->sp[i]);
    return range_integrate(m, axis, move_time, &is->sm[i]);
}

static inline int
is_shaped(struct input_shaper *is, int axis_ind)
{
    return is->sp[axis_ind].num_pulses || is->sm[axis_ind].hst;
}

// Optimized calc_position when only x axis is needed
static double
shaper_x_calc_position(struct stepper_kinematics *sk, struct move *m
                       , double move_time)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    if (!is_shaped(is, 0))
        return is->orig_sk->calc_position_cb(is->orig_sk, m, move_time);
    is->m.start_pos.x = shaped_position(is, m, 'x', move_time);
    return is->orig_sk->calc_position_cb(is->orig_sk, &is->m, DUMMY_T);
}

// Optimized calc_position when only y axis is needed
static double
shaper_y_calc_position(struct stepper_kinematics *sk, struct move *m
                       , double move_time)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    if (!is_shaped(is, 1))
        return is->orig_sk->calc_position_cb(is->orig_sk, m, move_time);
    is->m.start_pos.y = shaped_position(is, m, 'y', move_time);
    return is->orig_sk->calc_position_cb(is->orig_sk, &is->m, DUMMY_T);
}

// Optimized calc_position when only z axis is needed
static double
shaper_z_calc_position(struct stepper_kinematics *sk, struct move *m
                       , double move_time)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    if (!is_shaped(is, 2))
        return is->orig_sk->calc_position_cb(is->orig_sk, m, move_time);
    is->m.start_pos.z = shaped_position(is, m, 'z', move_time);
    return is->orig_sk->calc_position_cb(is->orig_sk, &is->m, DUMMY_T);
}

// General calc_position for all x, y, and z axes
static double
shaper_xyz_calc_position(struct stepper_kinematics *sk, struct move *m
                         , double move_time)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    if (!is_shaped(is, 0) && !is_shaped(is, 1) && !is_shaped(is, 2))
        return is->orig_sk->calc_position_cb(is->orig_sk, m, move_time);
    is->m.start_pos = move_get_coord(m, move_time);
    if (is_shaped(is, 0))
        is->m.start_pos.x = shaped_position(is, m, 'x', move_time);
    if (is_shaped(is, 1))
        is->m.start_pos.y = shaped_position(is, m, 'y', move_time);
    if (is_shaped(is, 2))
        is->m.start_pos.z = shaped_position(is, m, 'z', move_time);
    return is->orig_sk->calc_position_cb(is->orig_sk, &is->m, DUMMY_T);
}

// A callback that forwards post_cb call to the original kinematics
static void
shaper_commanded_pos_post_fixup(struct stepper_kinematics *sk)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    is->orig_sk->commanded_pos = sk->commanded_pos;
    is->orig_sk->post_cb(is->orig_sk);
    sk->commanded_pos = is->orig_sk->commanded_pos;
}

static void
shaper_note_generation_time(struct input_shaper *is)
{
    double pre_active = 0., post_active = 0.;
    int i;
    for (i = 0; i < ARRAY_SIZE(KIN_FLAGS); i++) {
        if (!(is->sk.active_flags & KIN_FLAGS[i]))
            continue;
        double pre = 0., post = 0.;
        struct shaper_pulses *sp = &is->sp[i];
        struct smoother *sm = &is->sm[i];
        if (sp->num_pulses) {
            pre = sp->pulses[sp->num_pulses-1].t;
            post = -sp->pulses[0].t;
        } else if (sm->hst) {
            pre = sm->hst + sm->t_offs;
            post = sm->hst - sm->t_offs;
        }
        if (pre > pre_active)
            pre_active = pre;
        if (post > post_active)
            post_active = post;
    }
    is->sk.gen_steps_pre_active = pre_active;
    is->sk.gen_steps_post_active = post_active;
}

void __visible
input_shaper_update_sk(struct stepper_kinematics *sk)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    int kin_flags = is->orig_sk->active_flags & (AF_X | AF_Y | AF_Z);
    if (kin_flags == AF_X)
        is->sk.calc_position_cb = shaper_x_calc_position;
    else if (kin_flags == AF_Y)
        is->sk.calc_position_cb = shaper_y_calc_position;
    else if (kin_flags == AF_Z)
        is->sk.calc_position_cb = shaper_z_calc_position;
    else
        is->sk.calc_position_cb = shaper_xyz_calc_position;
    is->sk.active_flags = is->orig_sk->active_flags;
    shaper_note_generation_time(is);
}

int __visible
input_shaper_set_sk(struct stepper_kinematics *sk
                    , struct stepper_kinematics *orig_sk)
{
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    if (orig_sk->active_flags == AF_X)
        is->sk.calc_position_cb = shaper_x_calc_position;
    else if (orig_sk->active_flags == AF_Y)
        is->sk.calc_position_cb = shaper_y_calc_position;
    else if (orig_sk->active_flags == AF_Z)
        is->sk.calc_position_cb = shaper_z_calc_position;
    else if (orig_sk->active_flags & (AF_X | AF_Y | AF_Z))
        is->sk.calc_position_cb = shaper_xyz_calc_position;
    else
        return -1;
    is->sk.active_flags = orig_sk->active_flags;
    is->orig_sk = orig_sk;
    is->sk.commanded_pos = orig_sk->commanded_pos;
    is->sk.last_flush_time = orig_sk->last_flush_time;
    is->sk.last_move_time = orig_sk->last_move_time;
    if (orig_sk->post_cb) {
        is->sk.post_cb = shaper_commanded_pos_post_fixup;
    }
    return 0;
}

int __visible
input_shaper_set_shaper_params(struct stepper_kinematics *sk, char axis
                               , int n, double a[], double t[])
{
    int axis_ind = axis-'x';
    if (axis_ind < 0 || axis_ind >= ARRAY_SIZE(KIN_FLAGS))
        return -1;
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    struct shaper_pulses *sp = &is->sp[axis_ind];
    int status = 0;
    // Ignore input shaper update if the axis is not active
    if (is->orig_sk->active_flags & KIN_FLAGS[axis_ind]) {
        status = init_shaper(n, a, t, sp);
        memset(&is->sm[axis_ind], 0, sizeof(is->sm[axis_ind]));
        shaper_note_generation_time(is);
    }
    return status;
}

// Use a polynomial smoother (a "smooth" input shaper) on an axis
int __visible
input_shaper_set_smoother_params(struct stepper_kinematics *sk, char axis
                                 , int n, double a[], double t_sm)
{
    int axis_ind = axis-'x';
    if (axis_ind < 0 || axis_ind >= ARRAY_SIZE(KIN_FLAGS))
        return -1;
    struct input_shaper *is = container_of(sk, struct input_shaper, sk);
    int status = 0;
    if (is->orig_sk->active_flags & KIN_FLAGS[axis_ind]) {
        status = init_smoother(n, a, t_sm, &is->sm[axis_ind]);
        is->sp[axis_ind].num_pulses = 0;
        shaper_note_generation_time(is);
    }
    return status;
}

struct stepper_kinematics * __visible
input_shaper_alloc(void)
{
    struct input_shaper *is = malloc(sizeof(*is));
    memset(is, 0, sizeof(*is));
    is->m.move_t = 2. * DUMMY_T;
    return &is->sk;
}
