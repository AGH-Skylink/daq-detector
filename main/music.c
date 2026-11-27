/*
 * Algorithm C: broadband MUSIC on the small triangle M1-M3 (azimuth only, speaker count from MDL).
 * Port of daq-sim/daq_sim/music.py (the specification is in its docstring). Called for EVERY frame (core 0, dsp.c):
 * the covariance decays also without voice; a result is produced only for voice frames.
 *
 * Number types (0.9.0): everything in float. The ESP32-S3 FPU is single precision only; in double (software) the
 * 40 eigen-decompositions and the 360 x 40 pseudospectrum took ~0.3 s per voice frame, now ~10 ms. The snapshots are
 * normalised (|x| = 1) and averaged over ~16 frames, so float keeps ~6 significant digits of every covariance entry,
 * far more than the noise allows; the results differ from the float64 Python reference by hundredths of a degree.
 *
 * Pseudospectrum: for a unit-modulus steering vector a and the Hermitian noise projector P,
 * a^H P a = tr P + 2 Re sum_{i<j} P_ij conj(a_i) a_j, so the table keeps z_ij = conj(a_i) a_j for the 3 mic pairs.
 */
#include <math.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "config.h"
#include "daq.h"

#define MU_N_MICS        3
#define MU_N_PAIRS       3              /* (0,1), (0,2), (1,2) */
#define MU_N_BANDS       40
#define AVG_FRAMES       16
#define LAMBDA           (1.0f - 1.0f / AVG_FRAMES)
#define MIN_WEIGHT       4.0f
#define MDL_PENALTY      2.0f        /* E2 (26.11.2026): 1 = standard MDL, counted reflections as speakers */
#define MU_AZ_STEP       2              /* coarse pseudospectrum step, deg (1 until 27.11.2026: C took ~32 ms per frame) */
#define MU_N_AZ          (360 / MU_AZ_STEP)
#define MU_BAND_LO_HZ    300.0
#define MU_BAND_HI_HZ    2800.0
#define DEN_MIN          1e-6f
#define JACOBI_SWEEPS    10

static const uint8_t MP_I[MU_N_PAIRS] = { 0, 0, 1 };
static const uint8_t MP_J[MU_N_PAIRS] = { 1, 2, 2 };

typedef struct {
    float re[MU_N_MICS][MU_N_MICS], im[MU_N_MICS][MU_N_MICS];
} cmat_t;

static cmat_t   s_R[MU_N_BANDS];
static float    s_w;
static int      s_bin[MU_N_BANDS];              /* FFT bin of each band */
static float    s_freq[MU_N_BANDS];
static float   *s_z;                            /* [band][az][pair][re, im] = conj(a_i) a_j, PSRAM */
static uint32_t s_version = UINT32_MAX;
static float    s_spec[MU_N_AZ];
static cmat_t   s_P[MU_N_BANDS];                /* noise-subspace projector per band, P = En En^H */

/* Steering phases of the 3 mics for azimuth az (deg) at frequency f */
static void steer(float az_deg, float f, float are[MU_N_MICS], float aim[MU_N_MICS])
{
    float ux = cosf(az_deg * (float)M_PI / 180.0f), uy = sinf(az_deg * (float)M_PI / 180.0f);
    float k = 2.0f * (float)M_PI * f / g_settings.speed_of_sound_mps;
    for (int m = 0; m < MU_N_MICS; m++) {
        float proj = (ux * g_settings.mic_xyz_mm[m][0] + uy * g_settings.mic_xyz_mm[m][1]) / 1000.0f;
        are[m] = cosf(k * proj);
        aim[m] = sinf(k * proj);
    }
}

static void pair_products(const float are[MU_N_MICS], const float aim[MU_N_MICS], float z[2 * MU_N_PAIRS])
{
    for (int q = 0; q < MU_N_PAIRS; q++) {
        int i = MP_I[q], j = MP_J[q];
        z[2 * q] = are[i] * are[j] + aim[i] * aim[j];        /* conj(a_i) a_j */
        z[2 * q + 1] = are[i] * aim[j] - aim[i] * are[j];
    }
}

static bool build_tables(void)
{
    if (!s_z) {
        s_z = heap_caps_malloc(sizeof(float) * 2 * MU_N_PAIRS * MU_N_BANDS * MU_N_AZ, MALLOC_CAP_SPIRAM);
        if (!s_z) {
            return false;
        }
    }
    int kc_lo = (int)ceil(MU_BAND_LO_HZ * DSP_FRAME_LEN / DAQ_SAMPLE_RATE_HZ);
    int kc_hi = (int)floor(MU_BAND_HI_HZ * DSP_FRAME_LEN / DAQ_SAMPLE_RATE_HZ);
    int n = kc_hi - kc_lo + 1;
    for (int b = 0; b < MU_N_BANDS; b++) {
        s_bin[b] = kc_lo + (b * (n - 1) + (MU_N_BANDS - 1) / 2) / (MU_N_BANDS - 1);
        s_freq[b] = (float)s_bin[b] * DAQ_SAMPLE_RATE_HZ / DSP_FRAME_LEN;
        for (int a = 0; a < MU_N_AZ; a++) {
            float are[MU_N_MICS], aim[MU_N_MICS];
            steer((float)(a * MU_AZ_STEP), s_freq[b], are, aim);
            pair_products(are, aim, &s_z[(b * MU_N_AZ + a) * 2 * MU_N_PAIRS]);
        }
    }
    s_version = g_daq.settings_version;
    return true;
}

/* Hermitian 3 x 3 eigen-decomposition (cyclic complex Jacobi). Eigenvalues ascending in w, eigenvectors in columns of V. */
static void eig3(const cmat_t *A0, float w[MU_N_MICS], float vre[MU_N_MICS][MU_N_MICS], float vim[MU_N_MICS][MU_N_MICS])
{
    float ar[MU_N_MICS][MU_N_MICS], ai[MU_N_MICS][MU_N_MICS];
    memcpy(ar, A0->re, sizeof(ar));
    memcpy(ai, A0->im, sizeof(ai));
    for (int i = 0; i < MU_N_MICS; i++) {
        for (int j = 0; j < MU_N_MICS; j++) {
            vre[i][j] = i == j ? 1.0f : 0.0f;
            vim[i][j] = 0.0f;
        }
    }
    for (int sweep = 0; sweep < JACOBI_SWEEPS; sweep++) {
        float off = 0.0f, diag = 0.0f;
        for (int i = 0; i < MU_N_MICS; i++) {
            for (int j = 0; j < MU_N_MICS; j++) {
                float v = ar[i][j] * ar[i][j] + ai[i][j] * ai[i][j];
                if (i == j) {
                    diag += v;
                } else {
                    off += v;
                }
            }
        }
        if (off <= 1e-12f * (diag > 1e-30f ? diag : 1e-30f)) {   /* ~ float rounding level */
            break;
        }
        for (int p = 0; p < MU_N_MICS - 1; p++) {
            for (int q = p + 1; q < MU_N_MICS; q++) {
                float r = hypotf(ar[p][q], ai[p][q]);
                if (r == 0.0f) {
                    continue;
                }
                float er = ar[p][q] / r, ei = ai[p][q] / r;
                float th = 0.5f * atan2f(2.0f * r, ar[q][q] - ar[p][p]);
                float c = cosf(th), s = sinf(th);
                /* J: J[p][p] = c, J[q][q] = c, J[p][q] = s e, J[q][p] = -s conj(e); A = J^H A J, V = V J */
                float jr[MU_N_MICS][MU_N_MICS] = { { 0 } }, ji[MU_N_MICS][MU_N_MICS] = { { 0 } };
                for (int i = 0; i < MU_N_MICS; i++) {
                    jr[i][i] = 1.0f;
                }
                jr[p][p] = c;
                jr[q][q] = c;
                jr[p][q] = s * er;
                ji[p][q] = s * ei;
                jr[q][p] = -s * er;
                ji[q][p] = s * ei;
                float tr[MU_N_MICS][MU_N_MICS], ti[MU_N_MICS][MU_N_MICS];
                for (int i = 0; i < MU_N_MICS; i++) {          /* T = A J */
                    for (int j = 0; j < MU_N_MICS; j++) {
                        float sr = 0.0f, si = 0.0f;
                        for (int k = 0; k < MU_N_MICS; k++) {
                            sr += ar[i][k] * jr[k][j] - ai[i][k] * ji[k][j];
                            si += ar[i][k] * ji[k][j] + ai[i][k] * jr[k][j];
                        }
                        tr[i][j] = sr;
                        ti[i][j] = si;
                    }
                }
                for (int i = 0; i < MU_N_MICS; i++) {          /* A = J^H T */
                    for (int j = 0; j < MU_N_MICS; j++) {
                        float sr = 0.0f, si = 0.0f;
                        for (int k = 0; k < MU_N_MICS; k++) {
                            sr += jr[k][i] * tr[k][j] + ji[k][i] * ti[k][j];
                            si += jr[k][i] * ti[k][j] - ji[k][i] * tr[k][j];
                        }
                        ar[i][j] = sr;
                        ai[i][j] = si;
                    }
                }
                for (int i = 0; i < MU_N_MICS; i++) {          /* V = V J */
                    float rr[MU_N_MICS], ri[MU_N_MICS];
                    for (int j = 0; j < MU_N_MICS; j++) {
                        float sr = 0.0f, si = 0.0f;
                        for (int k = 0; k < MU_N_MICS; k++) {
                            sr += vre[i][k] * jr[k][j] - vim[i][k] * ji[k][j];
                            si += vre[i][k] * ji[k][j] + vim[i][k] * jr[k][j];
                        }
                        rr[j] = sr;
                        ri[j] = si;
                    }
                    memcpy(vre[i], rr, sizeof(rr));
                    memcpy(vim[i], ri, sizeof(ri));
                }
            }
        }
    }
    /* sort ascending (eigenvalue order of numpy eigh) */
    int idx[MU_N_MICS] = { 0, 1, 2 };
    for (int i = 1; i < MU_N_MICS; i++) {
        for (int j = i; j > 0 && ar[idx[j]][idx[j]] < ar[idx[j - 1]][idx[j - 1]]; j--) {
            int t = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = t;
        }
    }
    float sr[MU_N_MICS][MU_N_MICS], si[MU_N_MICS][MU_N_MICS];
    for (int j = 0; j < MU_N_MICS; j++) {
        w[j] = ar[idx[j]][idx[j]];
        for (int i = 0; i < MU_N_MICS; i++) {
            sr[i][j] = vre[i][idx[j]];
            si[i][j] = vim[i][idx[j]];
        }
    }
    memcpy(vre, sr, sizeof(sr));
    memcpy(vim, si, sizeof(si));
}

/* d_b = a^H P a / M from the pair products z_ij = conj(a_i) a_j (|a_i| = 1) */
static inline float den(int b, const float z[2 * MU_N_PAIRS])
{
    const cmat_t *P = &s_P[b];
    float sum = P->re[0][0] + P->re[1][1] + P->re[2][2];
    for (int q = 0; q < MU_N_PAIRS; q++) {
        int i = MP_I[q], j = MP_J[q];
        sum += 2.0f * (P->re[i][j] * z[2 * q] - P->im[i][j] * z[2 * q + 1]);
    }
    return sum / MU_N_MICS;
}

static float mean_den_at(float az_deg)
{
    float total = 0.0f;
    for (int b = 0; b < MU_N_BANDS; b++) {
        float are[MU_N_MICS], aim[MU_N_MICS], z[2 * MU_N_PAIRS];
        steer(az_deg, s_freq[b], are, aim);
        pair_products(are, aim, z);
        total += den(b, z);
    }
    return total / MU_N_BANDS;
}

/* Pseudospectrum at any azimuth, steering computed on the fly (refinement between the coarse points) */
static float spec_at(float az_deg)
{
    float sum = 0.0f;
    for (int b = 0; b < MU_N_BANDS; b++) {
        float are[MU_N_MICS], aim[MU_N_MICS], z[2 * MU_N_PAIRS];
        steer(az_deg, s_freq[b], are, aim);
        pair_products(are, aim, z);
        float d = den(b, z);
        sum += 1.0f / (d > DEN_MIN ? d : DEN_MIN);
    }
    return sum / MU_N_BANDS;
}

void music_reset(void)
{
    memset(s_R, 0, sizeof(s_R));
    s_w = 0.0f;
}

bool localize_c(const dsp_result_t *r, loc_result_t *out)
{
    memset(out, 0, sizeof(*out));
    out->alg = 'C';
    out->kind = '-';
    if (s_version != g_daq.settings_version && !build_tables()) {
        return r->voice;
    }
    for (int b = 0; b < MU_N_BANDS; b++) {
        for (int i = 0; i < MU_N_MICS; i++) {
            for (int j = 0; j < MU_N_MICS; j++) {
                s_R[b].re[i][j] *= LAMBDA;
                s_R[b].im[i][j] *= LAMBDA;
            }
        }
    }
    s_w *= LAMBDA;
    if (!r->voice || !r->xr[0]) {
        return false;
    }

    /* covariance update: whitened snapshot of each band's bin */
    for (int b = 0; b < MU_N_BANDS; b++) {
        int k = s_bin[b] - r->k_lo;
        float xr[MU_N_MICS], xi[MU_N_MICS], e = 0.0f;
        for (int m = 0; m < MU_N_MICS; m++) {
            xr[m] = r->xr[m][k];
            xi[m] = r->xi[m][k];
            e += xr[m] * xr[m] + xi[m] * xi[m];
        }
        if (e <= 1e-20f) {
            continue;
        }
        float s = 1.0f / sqrtf(e);
        for (int m = 0; m < MU_N_MICS; m++) {
            xr[m] *= s;
            xi[m] *= s;
        }
        for (int i = 0; i < MU_N_MICS; i++) {
            for (int j = 0; j < MU_N_MICS; j++) {   /* x_i conj(x_j) */
                s_R[b].re[i][j] += xr[i] * xr[j] + xi[i] * xi[j];
                s_R[b].im[i][j] += xi[i] * xr[j] - xr[i] * xi[j];
            }
        }
    }
    s_w += 1.0f;
    if (s_w < MIN_WEIGHT) {
        return true;
    }

    /* eigen-decomposition and MDL, k = 1 or 2 */
    static float w[MU_N_BANDS][MU_N_MICS], vre[MU_N_BANDS][MU_N_MICS][MU_N_MICS], vim[MU_N_BANDS][MU_N_MICS][MU_N_MICS];
    float mdl[3] = { INFINITY, 0.0f, 0.0f };
    float logn = logf(s_w);
    for (int b = 0; b < MU_N_BANDS; b++) {
        eig3(&s_R[b], w[b], vre[b], vim[b]);
        float lam[MU_N_MICS] = { w[b][2], w[b][1], w[b][0] };   /* descending */
        for (int i = 0; i < MU_N_MICS; i++) {
            if (lam[i] < 1e-12f * lam[0]) {
                lam[i] = 1e-12f * lam[0];
            }
        }
        for (int k = 1; k <= 2; k++) {
            float sl = 0.0f, sa = 0.0f;
            for (int i = k; i < MU_N_MICS; i++) {
                sl += logf(lam[i]);
                sa += lam[i];
            }
            int t = MU_N_MICS - k;
            float log_ratio = sl / t - logf(sa / t);              /* ln(geometric / arithmetic mean) */
            mdl[k] += -s_w * t * log_ratio + MDL_PENALTY * 0.5f * k * (2 * MU_N_MICS - k) * logn;
        }
    }
    int count = mdl[2] < mdl[1] ? 2 : 1;

    /* noise projectors: eigenvectors of the MU_N_MICS - count smallest eigenvalues */
    for (int b = 0; b < MU_N_BANDS; b++) {
        memset(&s_P[b], 0, sizeof(cmat_t));
        for (int e = 0; e < MU_N_MICS - count; e++) {
            for (int i = 0; i < MU_N_MICS; i++) {
                for (int j = 0; j < MU_N_MICS; j++) {   /* v_i conj(v_j) */
                    s_P[b].re[i][j] += vre[b][i][e] * vre[b][j][e] + vim[b][i][e] * vim[b][j][e];
                    s_P[b].im[i][j] += vim[b][i][e] * vre[b][j][e] - vre[b][i][e] * vim[b][j][e];
                }
            }
        }
    }

    /* pseudospectrum on the coarse MU_AZ_STEP grid */
    for (int a = 0; a < MU_N_AZ; a++) {
        float sum = 0.0f;
        for (int b = 0; b < MU_N_BANDS; b++) {
            float d = den(b, &s_z[(b * MU_N_AZ + a) * 2 * MU_N_PAIRS]);
            sum += 1.0f / (d > DEN_MIN ? d : DEN_MIN);
        }
        s_spec[a] = sum / MU_N_BANDS;
    }

    /* the `count` largest local maxima, parabolic refinement */
    int best[2] = { -1, -1 };
    for (int a = 0; a < MU_N_AZ; a++) {
        float y = s_spec[a];
        if (!(y > s_spec[(a + MU_N_AZ - 1) % MU_N_AZ] && y >= s_spec[(a + 1) % MU_N_AZ])) {
            continue;
        }
        if (best[0] < 0 || y > s_spec[best[0]]) {
            best[1] = best[0];
            best[0] = a;
        } else if (best[1] < 0 || y > s_spec[best[1]]) {
            best[1] = a;
        }
    }
    int n = 0;
    for (int s = 0; s < count && s < 2; s++) {
        int a = best[s];
        if (a < 0) {
            break;
        }
        /* 1 deg values around the coarse peak: the odd ones computed, the even ones from the coarse grid; then the
         * parabola through the best 1 deg value and its neighbours, as on the old 1 deg grid */
        float c = (float)(a * MU_AZ_STEP);
        float y[5] = { s_spec[(a + MU_N_AZ - 1) % MU_N_AZ], spec_at(c - 1.0f), s_spec[a], spec_at(c + 1.0f),
                       s_spec[(a + 1) % MU_N_AZ] };   /* c-2 .. c+2 */
        int m = 2;
        if (y[1] > y[m]) {
            m = 1;
        }
        if (y[3] > y[m]) {
            m = 3;
        }
        float ym = y[m - 1], y0 = y[m], yp = y[m + 1];
        float d = ym - 2.0f * y0 + yp;
        float delta = d != 0.0f ? 0.5f * (ym - yp) / d : 0.0f;
        float az = fmodf(c + (m - 2) + delta, 360.0f);
        if (az < 0.0f) {
            az += 360.0f;
        }
        float conf = 1.0f - mean_den_at(az);
        out->src[n++] = (loc_source_t) {
            .az_deg = az, .el_deg = 0.0f, .dist_m = 0.0f,
            .confidence = conf < 0.0f ? 0.0f : (conf > 1.0f ? 1.0f : conf), .kind = 'D',
        };
    }
    out->n_sources = (uint8_t)n;
    out->kind = n ? 'D' : '-';
    return true;
}
