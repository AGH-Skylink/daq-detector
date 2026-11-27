/*
 * Tracker mode 4 "K" (0.9.0): one azimuth Kalman filter (constant velocity) over the directions of every frame, and
 * since 27.11.2026 a second one for the elevation (az x el, one speaker).
 * Port of tools/pc_localize.py (AzKalman, group_direction), tuned there on a 112 s session of the prototype with a
 * source walking round the array: median error 2.9 deg, 1.7 % of errors > 30 deg (old tracker 10.5 deg / 12 %).
 *
 * Measurements of a voice frame, each with its own accuracy and outlier gate:
 *   G = plane wave from the 3 body pairs (M1-M3), R = the same from the 3 arm pairs (M4-M6) - both computed here
 *   from the GCC-PHAT time differences, so they work whatever algorithm is selected - and the first source of the
 *   selected algorithm (A, B or C). Directions of the groups are used as they are (no rotation between the groups):
 *   the geometry in NVS must be right.
 * Elevation (27.11.2026, half circle over the array, det_20261127_130303 / 130422): the elevation of the algorithm
 * source (A, B; C has none) goes through its own constant-velocity filter with a gate, so the frames with a wrong
 * elevation (~25 %, mostly ~45 deg too low) are dropped; near the zenith the azimuth means little, so the azimuth
 * noise and the minimum gate grow as 1 / cos(elevation) (at most 1 / K_COS_EL_MIN). On those logs: frame-to-frame
 * jumps > 15 deg 164 / 52 -> 2 / 4, the azimuth-only logs are unchanged. Before, the elevation was the one of the most
 * accurate accepted measurement.
 * Output: at most one track (id changes when the filter restarts after a long silence), only while the last accepted
 * measurement is at most K_HOLD_S old.
 * Small (2 states), so double is fine. Called from dsp.c for every frame (loc task or replay), not thread safe.
 */
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "config.h"
#include "daq.h"

#define HOP_S              ((double)DSP_HOP / DAQ_SAMPLE_RATE_HZ)
/* Tuned 27.11.2026 on the 3 device CSVs (det_20261127_113641 / 113750 / 113819: music, source going round the array
 * at 1-1.5 m, algorithms C / A / B) against a monotone fit of all measurements (tools: see the commit message):
 * backward motion 205 / 105 / 104 deg -> 37 / 15 / 27 deg, jumps > 15 deg per frame 1 / 3 / 0 -> 0, median error
 * 2.0-2.3 deg -> 2.0-2.1 deg, coverage 97-99 %. Before: Q 6400, gate min 20, reacquire 5, max speed 90, coast damp
 * 0.7, noise G 14.3 / A 6.0 / B 6.9 / C 14.3, G closure 25 us, cos_el >= 0.2. */
#define K_Q                800.0      /* acceleration noise (deg/s^2)^2: smoother, still follows a person walking round */
#define K_GATE_SIGMA       3.5
#define K_GATE_MIN_DEG     30.0
#define K_REACQUIRE        12         /* frames in a row outside the gate that agree -> jump to them (~0.4 s) */
#define K_PENDING_MAX      32
#define K_HOLD_S           0.8        /* reported this long after the last accepted measurement */
#define K_RESET_S          3.0        /* after this long without measurements the next one restarts the filter */
#define K_MAX_SPEED_DPS    60.0       /* 30 fitted the logs best (slow walk); 60 keeps faster movement, costs little */
#define K_COAST_DAMP       1.0        /* speed factor per frame without an accepted measurement (held speed is still
                                       * zeroed after K_HOLD_S) */
#define K_START_SPEED_SD   60.0

/* robust error of each method on the tuning session [deg] */
#define K_NOISE_A          10.0
#define K_NOISE_B          15.0
#define K_NOISE_G          10.0
#define K_NOISE_R          7.7
#define K_NOISE_C          10.0

/* elevation filter (az x el logs of 27.11.2026; Q 1600 and gate 3.5 sigma until the SRP + Kalman logs 134724-134816:
 * the gate let nearly every B elevation through, the track drifted up to ~40 deg on a ~15 deg horizontal circle) */
#define K_Q_EL             200.0      /* (deg/s^2)^2 */
#define K_EL_GATE_SIGMA    2.5
#define K_NOISE_EL         18.0       /* deg, A and B */
#define K_EL_GATE_MIN_DEG  10.0
#define K_EL_START_SD      90.0       /* start without an elevation measurement (C, G and R only) */
#define K_EL_SPEED_SD      30.0
#define K_COS_EL_MIN       0.35       /* azimuth noise x at most 1 / 0.35 near the zenith (elevation > ~70 deg) */

/* group checks (pc_localize CLOSURE_MAX_US): |tau_ab - tau_ac + tau_bc| */
#define G_CLOSURE_MAX_US   40.0
#define GROUP_COS_EL_MIN   0.5        /* smaller: delays ~0, the group direction is random (flips by 180 deg) */
#define R_CLOSURE_MAX_US   80.0

typedef struct {
    double az, el, sigma;
    bool has_el;                  /* el is a measurement (algorithm A / B); G, R and C give the azimuth only */
} meas_t;

static bool    s_have;
static double  s_x[2];            /* azimuth deg, speed deg/s */
static double  s_p[2][2];
static double  s_e[2];            /* elevation deg, speed deg/s */
static double  s_pe[2][2];
static int     s_since = 1000000; /* frames since the last accepted measurement */
static double  s_pending[K_PENDING_MAX];
static int     s_npend;
static uint8_t s_id;

static double wrap180(double d)
{
    d = fmod(d + 180.0, 360.0);
    if (d < 0.0) {
        d += 360.0;
    }
    return d - 180.0;
}

static double circ_mean(const double *deg, int n)
{
    double sx = 0.0, sy = 0.0;
    for (int i = 0; i < n; i++) {
        sx += cos(deg[i] * M_PI / 180.0);
        sy += sin(deg[i] * M_PI / 180.0);
    }
    double a = atan2(sy, sx) * 180.0 / M_PI;
    return a < 0.0 ? a + 360.0 : a;
}

/* Pair index in the CSV / dsp_result_t order (0,1), (0,2), ... (4,5) */
static int pair_index(int i, int j)
{
    static const uint8_t PI_[DSP_NUM_PAIRS] = { 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 4 };
    static const uint8_t PJ_[DSP_NUM_PAIRS] = { 1, 2, 3, 4, 5, 2, 3, 4, 5, 3, 4, 5, 4, 5, 5 };
    for (int p = 0; p < DSP_NUM_PAIRS; p++) {
        if (PI_[p] == i && PJ_[p] == j) {
            return p;
        }
    }
    return 0;
}

/* Plane wave from the 3 pairs of one group (mics assumed in a horizontal plane): azimuth, |elevation|, closure;
 * a = first mic of the group (0 body, 3 arms). g->ok = consistent enough for the filter. */
static void group_fit(const dsp_result_t *r, int a, group_dir_t *g_out)
{
    bool arms = a >= 3;
    memset(g_out, 0, sizeof(*g_out));
    const int g[3] = { a, a + 1, a + 2 };
    const int pi[3] = { g[0], g[0], g[1] }, pj[3] = { g[1], g[2], g[2] };
    double rows[3][2], y[3];
    for (int k = 0; k < 3; k++) {
        const float *mi = g_settings.mic_xyz_mm[pi[k]], *mj = g_settings.mic_xyz_mm[pj[k]];
        rows[k][0] = (mj[0] - mi[0]) / 1000.0;
        rows[k][1] = (mj[1] - mi[1]) / 1000.0;
        y[k] = r->tau_us[pair_index(pi[k], pj[k])] * 1e-6;
    }
    /* 2 x 2 normal equations */
    double a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
    for (int k = 0; k < 3; k++) {
        a00 += rows[k][0] * rows[k][0];
        a01 += rows[k][0] * rows[k][1];
        a11 += rows[k][1] * rows[k][1];
        b0 += rows[k][0] * y[k];
        b1 += rows[k][1] * y[k];
    }
    double det = a00 * a11 - a01 * a01;
    if (fabs(det) < 1e-20) {
        return;
    }
    double vx = (a11 * b0 - a01 * b1) / det, vy = (a00 * b1 - a01 * b0) / det;
    double c = g_settings.speed_of_sound_mps;
    double closure_us = (y[0] - y[1] + y[2]) * 1e6;
    double cos_el = sqrt(vx * vx + vy * vy) * c;
    double az = atan2(vy, vx) * 180.0 / M_PI;
    g_out->az = (float)(az < 0.0 ? az + 360.0 : az);
    g_out->el = (float)(acos(cos_el < 1.0 ? cos_el : 1.0) * 180.0 / M_PI);
    g_out->cos_el = (float)cos_el;
    g_out->closure_us = (float)closure_us;
    g_out->ok = fabs(closure_us) <= (arms ? R_CLOSURE_MAX_US : G_CLOSURE_MAX_US) && cos_el >= GROUP_COS_EL_MIN && cos_el <= 1.3;
}

void group_directions(const dsp_result_t *r, group_dir_t *body, group_dir_t *arms)
{
    group_fit(r, 0, body);
    group_fit(r, 3, arms);
}

/* Debug state of the last kalman_update() (detection CSV) */
static kalman_debug_t s_dbg;

void kalman_debug(kalman_debug_t *out)
{
    *out = s_dbg;
}

/* constant velocity: F = [[1, dt], [0, 1]], Q = q [[dt^4/4, dt^3/2], [dt^3/2, dt^2]] */
static void predict(double x[2], double p[2][2], double q, double dt)
{
    x[0] += dt * x[1];
    double p00 = p[0][0] + dt * (p[1][0] + p[0][1]) + dt * dt * p[1][1];
    double p01 = p[0][1] + dt * p[1][1];
    double p10 = p[1][0] + dt * p[1][1];
    double p11 = p[1][1];
    p[0][0] = p00 + q * dt * dt * dt * dt / 4.0;
    p[0][1] = p01 + q * dt * dt * dt / 2.0;
    p[1][0] = p10 + q * dt * dt * dt / 2.0;
    p[1][1] = p11 + q * dt * dt;
}

/* scalar measurement of x[0] with innovation y and variance s = p[0][0] + r */
static void correct(double x[2], double p[2][2], double y, double s)
{
    double k0 = p[0][0] / s, k1 = p[1][0] / s;
    x[0] += k0 * y;
    x[1] += k1 * y;
    double r0 = p[0][0], r1 = p[0][1];   /* P -= k P[0, :] */
    p[0][0] -= k0 * r0;
    p[0][1] -= k0 * r1;
    p[1][0] -= k1 * r0;
    p[1][1] -= k1 * r1;
}

static void start(const meas_t *m, int n, double az)
{
    int best = 0;
    for (int i = 1; i < n; i++) {
        if (m[i].sigma < m[best].sigma) {
            best = i;
        }
    }
    s_x[0] = isnan(az) ? m[best].az : az;
    s_x[1] = 0.0;
    memset(s_p, 0, sizeof(s_p));
    s_p[0][0] = m[best].sigma * m[best].sigma;
    s_p[1][1] = K_START_SPEED_SD * K_START_SPEED_SD;
    memset(s_pe, 0, sizeof(s_pe));
    s_e[0] = 0.0;
    s_e[1] = 0.0;
    s_pe[0][0] = K_EL_START_SD * K_EL_START_SD;
    for (int i = 0; i < n; i++) {
        if (m[i].has_el) {
            s_e[0] = m[i].el;
            s_pe[0][0] = K_NOISE_EL * K_NOISE_EL;
            break;
        }
    }
    s_pe[1][1] = K_EL_SPEED_SD * K_EL_SPEED_SD;
    s_since = 0;
    s_npend = 0;
    s_have = true;
    s_id = s_id == 255 ? 1 : s_id + 1;
    s_dbg.event = isnan(az) ? 'S' : 'J';
    s_dbg.n_used = 1;     /* start (first / after a reset) or jump to agreeing outliers */
}

/* One frame; returns false before the first measurement. *age_s = time since the last accepted measurement */
static bool step(meas_t *m, int n, double *az, double *el, double *age_s)
{
    const double dt = HOP_S;
    if (n > 0 && s_have && s_since * dt > K_RESET_S) {
        s_have = false;                               /* long silence: start afresh on this measurement */
    }
    s_dbg.n_meas = (uint8_t)n;
    s_dbg.n_used = 0;
    if (s_have) {
        predict(s_x, s_p, K_Q, dt);
        predict(s_e, s_pe, K_Q_EL, dt);
    }
    s_since++;
    if (n > 0) {
        if (!s_have) {
            start(m, n, NAN);
        } else {
            /* most accurate first */
            for (int i = 1; i < n; i++) {
                for (int j = i; j > 0 && m[j].sigma < m[j - 1].sigma; j--) {
                    meas_t t = m[j];
                    m[j] = m[j - 1];
                    m[j - 1] = t;
                }
            }
            int used = 0;
            double ce = cos(s_e[0] * M_PI / 180.0);
            ce = ce > K_COS_EL_MIN ? ce : K_COS_EL_MIN;
            for (int i = 0; i < n; i++) {
                double sa = m[i].sigma / ce;
                double yv = wrap180(m[i].az - s_x[0]);
                double s = s_p[0][0] + sa * sa;
                double gate = K_GATE_SIGMA * sqrt(s);
                if (fabs(yv) <= (gate > K_GATE_MIN_DEG / ce ? gate : K_GATE_MIN_DEG / ce)) {
                    correct(s_x, s_p, yv, s);
                    used++;
                }
                if (m[i].has_el) {
                    double ye = m[i].el - s_e[0];
                    double se = s_pe[0][0] + K_NOISE_EL * K_NOISE_EL;
                    double egate = K_EL_GATE_SIGMA * sqrt(se);
                    if (fabs(ye) <= (egate > K_EL_GATE_MIN_DEG ? egate : K_EL_GATE_MIN_DEG)) {
                        correct(s_e, s_pe, ye, se);
                        used++;
                    }
                }
            }
            s_dbg.n_used = (uint8_t)used;
            if (used) {
                s_since = 0;
                s_npend = 0;
            } else {
                s_x[1] *= K_COAST_DAMP;
                double az_m[DAQ_BLE_MAX_SOURCES + 4];
                int k = 0;
                for (int i = 0; i < n && k < (int)(sizeof(az_m) / sizeof(az_m[0])); i++) {
                    az_m[k++] = m[i].az;
                }
                if (s_npend == K_PENDING_MAX) {
                    memmove(s_pending, s_pending + 1, (K_PENDING_MAX - 1) * sizeof(double));
                    s_npend--;
                }
                s_pending[s_npend++] = circ_mean(az_m, k);
                if (s_npend >= K_REACQUIRE) {
                    double c = circ_mean(s_pending, s_npend), worst = 0.0;
                    for (int i = 0; i < s_npend; i++) {
                        double d = fabs(wrap180(s_pending[i] - c));
                        worst = d > worst ? d : worst;
                    }
                    if (worst < K_GATE_MIN_DEG / ce) {
                        start(m, n, c);                       /* the source moved fast: jump to it */
                    }
                }
            }
        }
        s_x[0] = fmod(s_x[0], 360.0);
        if (s_x[0] < 0.0) {
            s_x[0] += 360.0;
        }
        s_e[0] = s_e[0] > 90.0 ? 90.0 : (s_e[0] < -90.0 ? -90.0 : s_e[0]);
    } else if (s_have) {
        s_x[1] *= K_COAST_DAMP;
    }
    if (s_have) {
        s_x[1] = s_x[1] > K_MAX_SPEED_DPS ? K_MAX_SPEED_DPS : (s_x[1] < -K_MAX_SPEED_DPS ? -K_MAX_SPEED_DPS : s_x[1]);
        s_e[1] = s_e[1] > K_MAX_SPEED_DPS ? K_MAX_SPEED_DPS : (s_e[1] < -K_MAX_SPEED_DPS ? -K_MAX_SPEED_DPS : s_e[1]);
    } else {
        return false;
    }
    if (s_since * dt > K_HOLD_S) {
        s_x[1] = 0.0;                                     /* held: the direction stays where it was */
        s_e[1] = 0.0;
    }
    *az = s_x[0];
    *el = s_e[0];
    *age_s = s_since * dt;
    return true;
}

void kalman_reset(void)
{
    s_have = false;
    s_since = 1000000;
    s_npend = 0;
}

int kalman_update(const dsp_result_t *r, const loc_result_t *loc, track_out_t out[DAQ_TRACK_MAX])
{
    meas_t m[3 + DAQ_BLE_MAX_SOURCES];
    int n = 0;
    s_dbg.event = '-';
    s_dbg.valid = false;
    if (r->voice) {
        group_dir_t g[2];
        group_directions(r, &g[0], &g[1]);
        for (int k = 0; k < 2; k++) {
            if (g[k].ok) {   /* fixed accuracy of each method, as pc_localize */
                m[n++] = (meas_t) { g[k].az, g[k].el, k ? K_NOISE_R : K_NOISE_G, false };
            }
        }
        if (loc && loc->n_sources > 0) {
            double sigma = loc->alg == 'A' ? K_NOISE_A : (loc->alg == 'B' ? K_NOISE_B : K_NOISE_C);
            m[n++] = (meas_t) { loc->src[0].az_deg, loc->src[0].el_deg, sigma, loc->alg != 'C' };
        }
    }
    double az, el, age;
    bool have = step(m, n, &az, &el, &age);
    double sd = sqrt(s_p[0][0] > 0.0 ? s_p[0][0] : 0.0);
    if (have) {
        s_dbg = (kalman_debug_t) { .n_meas = s_dbg.n_meas, .n_used = s_dbg.n_used, .event = s_dbg.event, .valid = true,
                                   .az = (float)az, .speed = (float)s_x[1], .sd = (float)sd, .el = (float)el,
                                   .age_s = (float)age };
    }
    if (!have || age > K_HOLD_S) {
        return 0;
    }
    out[0] = (track_out_t) {
        .id = s_id, .az_deg = (float)az, .el_deg = (float)el, .dist_m = 0.0f,
        .confidence = (float)(1.0 / (1.0 + sd / 10.0)),   /* 0.5 at 10 deg standard deviation */
    };
    return 1;
}
