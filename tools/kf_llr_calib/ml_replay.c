/* Fast replay of the fine-stage CV Kalman filter for calib.py part 2M (same maths as the numpy ml_replay; compiled on demand with gcc).
 * Layout: B sequences padded to L; n[b] valid measurements (prefix); t[b*L+k]; z[(b*L+k)*3+i]; Rw[((b*L+k)*3+i)*3+j] (work frame, symmetric);
 * qa[3] = (q_xy, q_xy, q_z).  Outputs per (b,k), k>=1: ok[b*L+k] (1 if an innovation was scored), d2, ld, dtout (gap to the previous measurement). */
#include <math.h>
#include <string.h>

static int inv3(const double A[3][3], double Ai[3][3], double *logdet) {
    double a = A[0][0], b = A[0][1], c = A[0][2], d = A[1][0], e = A[1][1], f = A[1][2], g = A[2][0], h = A[2][1], i = A[2][2];
    double c00 = e * i - f * h, c01 = -(d * i - f * g), c02 = d * h - e * g;
    double det = a * c00 + b * c01 + c * c02;
    if (!(det > 0.0)) return 0;
    double id = 1.0 / det;
    Ai[0][0] = c00 * id; Ai[0][1] = -(b * i - c * h) * id; Ai[0][2] = (b * f - c * e) * id;
    Ai[1][0] = c01 * id; Ai[1][1] = (a * i - c * g) * id; Ai[1][2] = -(a * f - c * d) * id;
    Ai[2][0] = c02 * id; Ai[2][1] = -(a * h - b * g) * id; Ai[2][2] = (a * e - b * d) * id;
    *logdet = log(det);
    return 1;
}

void ml_replay_c(int B, int L, const int *n, const double *t, const double *z, const double *Rw, const double *qa,
                 double *ll_out, int *cnt_out, int *ok, double *d2o, double *ldo, double *dto) {
    double ll = 0.0; int cnt = 0;
    const double LOG2PI3 = 3.0 * log(2.0 * M_PI);
    for (int b = 0; b < B; b++) {
        double x[6], P[6][6];
        memset(P, 0, sizeof(P));
        const double *R0 = Rw + ((size_t)(b * L) * 9);
        for (int i = 0; i < 3; i++) { x[i] = z[(size_t)(b * L) * 3 + i]; x[3 + i] = 0.0; P[3 + i][3 + i] = 1.0; for (int j = 0; j < 3; j++) P[i][j] = R0[i * 3 + j]; }
        for (int k = 1; k < n[b]; k++) {
            size_t idx = (size_t)(b * L + k);
            double dt = t[idx] - t[idx - 1];
            ok[idx] = 0;
            if (!(dt > 1e-9)) continue;
            /* predict */
            double Pp[6][6];
            for (int i = 0; i < 3; i++) x[i] += dt * x[3 + i];
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
                Pp[i][j] = P[i][j] + dt * (P[i][3 + j] + P[3 + i][j]) + dt * dt * P[3 + i][3 + j];
                Pp[i][3 + j] = P[i][3 + j] + dt * P[3 + i][3 + j];
                Pp[3 + i][j] = P[3 + i][j] + dt * P[3 + i][3 + j];
                Pp[3 + i][3 + j] = P[3 + i][3 + j];
            }
            for (int a = 0; a < 3; a++) {
                Pp[a][a] += qa[a] * dt * dt * dt / 3.0; Pp[a][3 + a] += qa[a] * dt * dt / 2.0; Pp[3 + a][a] += qa[a] * dt * dt / 2.0; Pp[3 + a][3 + a] += qa[a] * dt;
            }
            const double *R = Rw + idx * 9;
            double S[3][3], Si[3][3], nu[3], ld;
            for (int i = 0; i < 3; i++) { nu[i] = z[idx * 3 + i] - x[i]; for (int j = 0; j < 3; j++) S[i][j] = Pp[i][j] + R[i * 3 + j]; }
            if (!inv3(S, Si, &ld)) { ok[idx] = 0; continue; }
            double d2 = 0.0;
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) d2 += nu[i] * Si[i][j] * nu[j];
            ll += -0.5 * (d2 + ld + LOG2PI3); cnt++;
            ok[idx] = 1; d2o[idx] = d2; ldo[idx] = ld; dto[idx] = dt;
            /* update (Joseph): K = Pp[:, :3] Si */
            double K[6][3];
            for (int i = 0; i < 6; i++) for (int j = 0; j < 3; j++) { double s = 0; for (int m = 0; m < 3; m++) s += Pp[i][m] * Si[m][j]; K[i][j] = s; }
            double IKH[6][6], T[6][6];
            for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) IKH[i][j] = (i == j ? 1.0 : 0.0) - (j < 3 ? K[i][j] : 0.0);
            for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) { double s = 0; for (int m = 0; m < 6; m++) s += IKH[i][m] * Pp[m][j]; T[i][j] = s; }
            for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) {
                double s = 0;
                for (int m = 0; m < 6; m++) s += T[i][m] * IKH[j][m];
                for (int m = 0; m < 3; m++) for (int l = 0; l < 3; l++) s += K[i][m] * R[m * 3 + l] * K[j][l];
                P[i][j] = s;
            }
            for (int i = 0; i < 6; i++) { double s = 0; for (int m = 0; m < 3; m++) s += K[i][m] * nu[m]; x[i] += s; }
        }
    }
    *ll_out = ll; *cnt_out = cnt;
}
