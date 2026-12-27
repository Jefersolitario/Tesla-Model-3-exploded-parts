// The slow part of field3d.py: what every little prism of steel, air, copper or magnet adds to the equations.
//
// The motor's flat mesh is pulled along the shaft, so each element is a prism between two layers. In it the magnetic field strength is
//     H = T0 - grad(W)
// where T0 is a known field that carries the currents (its curl is the current) and W is the unknown, one number per node.
// No flux may appear or vanish: div B(H) = 0. That is the same as saying that the energy below has its minimum at the right W.
#include <math.h>
#include <omp.h>
#include <stdlib.h>
#include <string.h>
#define MU0 1.25663706143591729539e-6

// B, dB/dH and energy of the steel, listed over asinh(H / H0)
static int NT;
static double S1, H0, *TB, *TD, *TW;
// 0: the true slope of the curve. Towards 1 the steel is taken to be stiffer than it is, for careful first steps far from the solution
static double SOFT = 0;
void soften(double x) { SOFT = x; }
void table(int n, double smax, double h0, const double *b, const double *d, const double *w) {
  NT = n; S1 = smax; H0 = h0;
  TB = malloc(n * 8); TD = malloc(n * 8); TW = malloc(n * 8);
  memcpy(TB, b, n * 8); memcpy(TD, d, n * 8); memcpy(TW, w, n * 8);
}
static inline void steel(double h, double *b, double *d, double *w) {
  double s = asinh(h / H0) / S1 * (NT - 1);
  if (s >= NT - 1) {
    double e = h - H0 * sinh(S1);
    *b = TB[NT - 1] + MU0 * e; *d = MU0; *w = TW[NT - 1] + TB[NT - 1] * e + .5 * MU0 * e * e;
    return;
  }
  int i = (int)s;
  double u = s - i, v = 1 - u;
  *b = TB[i] * v + TB[i + 1] * u; *d = TD[i] * v + TD[i + 1] * u; *w = TW[i] * v + TW[i + 1] * u;
}

/* n2 nodes in each plane, nt triangles, nl layers, ne edges in each plane
   tri[nt][3], edge[nt][3] (edge k joins corners k and k+1), es[nt][3] its direction, b and c[nt][3] slopes of the corner functions, area[nt]
   dz[nl]; mat[nl][nt]: 0 air or copper, 1 stacked steel sheets, 2 solid steel, 3 magnet with remanence mx, my (T) and permeability mur
   kfe: share of the stack that is steel, muz: permeability across the sheets
   t[nl+1][ne]: T0 along every edge; W[nl+1][n2]
   rep, sgn: which free unknown stands for a node, and with which sign (the next pole is the same with the other sign)
   out: r = -dF/dW at every node; K, when want is set: second derivatives, rows as pattern() lists them; Bout: B in the middle of every prism
   returns the energy F */
double assemble(int n2, int nt, int nl, int ne, const int *tri, const int *edge, const double *es, const double *b, const double *c, const double *area,
    const double *dz, const unsigned char *mat, const double *mx, const double *my, double mur, double kfe, double muz, const double *t, const double *W,
    double *r, int want, const int *rep, const double *sgn, int nf, const int *ptr2, const int *pos2, double *K, long nnz, double *Bout) {
  double F = 0;
  int nth = omp_get_max_threads();
  long nr = (long)(nl + 1) * n2, z2 = ptr2[nf];
  double **R = calloc(nth, sizeof(void *)), **KK = calloc(nth, sizeof(void *));
  #define START(k, i) ((k) == 0 ? 2L * ptr2[i] : (2L * z2 + 3L * z2 * ((k) - 1) + ((k) == nl ? 2L : 3L) * ptr2[i]))
  static const double g[2] = {0.21132486540518712, 0.78867513459481288};  // two heights in the layer
  static const double L[3][3] = {{2. / 3, 1. / 6, 1. / 6}, {1. / 6, 2. / 3, 1. / 6}, {1. / 6, 1. / 6, 2. / 3}};  // three places in the triangle
  #pragma omp parallel reduction(+ : F)
  {
    int me = omp_get_thread_num();
    double *rr = calloc(nr, 8), *kk = want ? calloc(nnz, 8) : 0;
    R[me] = rr; KK[me] = kk;
    #pragma omp for schedule(static)
    for (int l = 0; l < nl; l++)
      for (int e = 0; e < nt; e++) {
        const int *v = tri + 3 * e;
        const double *be = b + 3 * e, *ce = c + 3 * e;
        int m = mat[l * (long)nt + e];
        double h = dz[l], vol = area[e] * h / 6, w0[3], w1[3], t0[3], t1[3];
        for (int i = 0; i < 3; i++) {
          int q = edge[3 * e + i];
          w0[i] = W[l * (long)n2 + v[i]]; w1[i] = W[(l + 1) * (long)n2 + v[i]];
          t0[i] = es[3 * e + i] * t[l * (long)ne + q]; t1[i] = es[3 * e + i] * t[(l + 1) * (long)ne + q];
        }
        double A[6][6], f[6] = {0}, Bs[3] = {0};
        if (want) memset(A, 0, sizeof A);
        for (int q = 0; q < 3; q++) {
          const double *y = L[q];
          double x0 = 0, y0 = 0, x1 = 0, y1 = 0, dw = 0;  // H in the plane below and in the plane above
          for (int i = 0; i < 3; i++) {
            int j = (i + 1) % 3;
            double ex = y[i] * be[j] - y[j] * be[i], ey = y[i] * ce[j] - y[j] * ce[i];
            x0 += t0[i] * ex - w0[i] * be[i]; y0 += t0[i] * ey - w0[i] * ce[i];
            x1 += t1[i] * ex - w1[i] * be[i]; y1 += t1[i] * ey - w1[i] * ce[i];
            dw += y[i] * (w1[i] - w0[i]);
          }
          double hz = -dw / h;
          for (int p = 0; p < 2; p++) {
            double u = g[p], o = 1 - u, hx = o * x0 + u * x1, hy = o * y0 + u * y1, B[3], D[6] = {0};  // D = dB/dH: xx yy xy zz xz yz
            if (m == 0) {
              F += vol * .5 * MU0 * (hx * hx + hy * hy + hz * hz);
              B[0] = MU0 * hx; B[1] = MU0 * hy; B[2] = MU0 * hz; D[0] = D[1] = D[3] = MU0;
            } else if (m == 3) {
              double mm = MU0 * mur;
              F += vol * (.5 * mm * (hx * hx + hy * hy + hz * hz) + hx * mx[e] + hy * my[e]);
              B[0] = mm * hx + mx[e]; B[1] = mm * hy + my[e]; B[2] = mm * hz; D[0] = D[1] = D[3] = mm;
            } else if (m == 1) {
              double H = sqrt(hx * hx + hy * hy) + 1e-9, bb, d, w;
              steel(H, &bb, &d, &w);
              bb = kfe * bb + (1 - kfe) * MU0 * H; d = kfe * d + (1 - kfe) * MU0;
              F += vol * (kfe * w + (1 - kfe) * .5 * MU0 * H * H + .5 * muz * hz * hz);
              double s = bb / H, k = (1 - SOFT) * (d - s) / (H * H);
              B[0] = s * hx; B[1] = s * hy; B[2] = muz * hz;
              D[0] = s + k * hx * hx; D[1] = s + k * hy * hy; D[2] = k * hx * hy; D[3] = muz;
            } else {
              double H = sqrt(hx * hx + hy * hy + hz * hz) + 1e-9, bb, d, w;
              steel(H, &bb, &d, &w);
              F += vol * w;
              double s = bb / H, k = (1 - SOFT) * (d - s) / (H * H);
              B[0] = s * hx; B[1] = s * hy; B[2] = s * hz;
              D[0] = s + k * hx * hx; D[1] = s + k * hy * hy; D[2] = k * hx * hy; D[3] = s + k * hz * hz; D[4] = k * hx * hz; D[5] = k * hy * hz;
            }
            double G[6][3];
            for (int i = 0; i < 3; i++) {
              G[i][0] = be[i] * o; G[i][1] = ce[i] * o; G[i][2] = -y[i] / h;
              G[i + 3][0] = be[i] * u; G[i + 3][1] = ce[i] * u; G[i + 3][2] = y[i] / h;
              Bs[i] += B[i] / 6;
            }
            for (int i = 0; i < 6; i++) f[i] += vol * (B[0] * G[i][0] + B[1] * G[i][1] + B[2] * G[i][2]);
            if (want)
              for (int i = 0; i < 6; i++) {
                double a0 = D[0] * G[i][0] + D[2] * G[i][1] + D[4] * G[i][2], a1 = D[2] * G[i][0] + D[1] * G[i][1] + D[5] * G[i][2], a2 = D[4] * G[i][0] + D[5] * G[i][1] + D[3] * G[i][2];
                for (int j = 0; j <= i; j++) A[i][j] += vol * (a0 * G[j][0] + a1 * G[j][1] + a2 * G[j][2]);
              }
          }
        }
        if (Bout) memcpy(Bout + 3 * (l * (long)nt + e), Bs, sizeof Bs);
        for (int i = 0; i < 6; i++) rr[(l + i / 3) * (long)n2 + v[i % 3]] += f[i];
        if (want)
          for (int i = 0; i < 6; i++) {
            int ki = l + i / 3, ni = v[i % 3], di = rep[ni];
            if (di < 0) continue;
            long st = START(ki, di);
            int len = ptr2[di + 1] - ptr2[di];
            for (int j = 0; j < 6; j++) {
              int kj = l + j / 3, nj = v[j % 3], blk = kj - ki + (ki ? 1 : 0);
              if (rep[nj] < 0) continue;
              kk[st + blk * (long)len + pos2[9 * e + 3 * (i % 3) + j % 3]] += (i >= j ? A[i][j] : A[j][i]) * sgn[ni] * sgn[nj];
            }
          }
      }
    #pragma omp for schedule(static)
    for (long i = 0; i < nr; i++) { double s = 0; for (int q = 0; q < nth; q++) s += R[q][i]; r[i] = s; }
    if (want) {
      #pragma omp for schedule(static)
      for (long i = 0; i < nnz; i++) { double s = 0; for (int q = 0; q < nth; q++) s += KK[q][i]; K[i] = s; }
    }
    #pragma omp barrier
    free(rr); free(kk);
  }
  free(R); free(KK);
  return F;
}

/* which unknowns share a prism: the flat pattern, once for the plane below, the plane itself and the plane above */
void pattern(int nl, int nf, const int *ptr2, const int *ind2, long *ptr, int *ind) {
  long o = 0;
  for (int k = 0; k <= nl; k++)
    for (int i = 0; i < nf; i++) {
      ptr[(long)k * nf + i] = o;
      for (int q = k ? k - 1 : 0; q <= (k < nl ? k + 1 : nl); q++)
        for (int a = ptr2[i]; a < ptr2[i + 1]; a++) ind[o++] = q * nf + ind2[a];
    }
  ptr[(long)(nl + 1) * nf] = o;
}

/* How the field W meets np current patterns tp[np][nl+1][ne] of one ampere each: lam[p] is the flux that pattern p catches. For pattern q, r is
   what one more ampere of it changes in the equations at every node, and the result is the same second derivative for the current itself */
double couple(int n2, int nt, int nl, int ne, const int *tri, const int *edge, const double *es, const double *b, const double *c, const double *area,
    const double *dz, const unsigned char *mat, double kfe, double muz, const double *t, const double *W, int np, const double *tp, double *lam, int q, double *r) {
  double S = 0;
  int nth = omp_get_max_threads();
  long nr = (long)(nl + 1) * n2, plane = (long)(nl + 1) * ne;
  double **R = calloc(nth, sizeof(void *));
  double *Lm = calloc((size_t)nth * (np + 8), 8);
  static const double g[2] = {0.21132486540518712, 0.78867513459481288};
  static const double L[3][3] = {{2. / 3, 1. / 6, 1. / 6}, {1. / 6, 2. / 3, 1. / 6}, {1. / 6, 1. / 6, 2. / 3}};
  #pragma omp parallel reduction(+ : S)
  {
    int me = omp_get_thread_num();
    double *rr = q >= 0 ? calloc(nr, 8) : 0, *lm = Lm + (size_t)me * (np + 8);
    R[me] = rr;
    double *p0 = malloc(np * 24), *p1 = malloc(np * 24);
    #pragma omp for schedule(static)
    for (int l = 0; l < nl; l++)
      for (int e = 0; e < nt; e++) {
        const int *v = tri + 3 * e;
        const double *be = b + 3 * e, *ce = c + 3 * e;
        int any = 0, m = mat[l * (long)nt + e];
        for (int p = 0; p < np; p++)
          for (int i = 0; i < 3; i++) {
            long o = p * plane + edge[3 * e + i];
            p0[3 * p + i] = es[3 * e + i] * tp[o + l * (long)ne]; p1[3 * p + i] = es[3 * e + i] * tp[o + (l + 1) * (long)ne];
            any |= p0[3 * p + i] != 0 || p1[3 * p + i] != 0;
          }
        if (!any) continue;
        double h = dz[l], vol = area[e] * h / 6, w0[3], w1[3], t0[3], t1[3], f[6] = {0};
        for (int i = 0; i < 3; i++) {
          int k = edge[3 * e + i];
          w0[i] = W[l * (long)n2 + v[i]]; w1[i] = W[(l + 1) * (long)n2 + v[i]];
          t0[i] = es[3 * e + i] * t[l * (long)ne + k]; t1[i] = es[3 * e + i] * t[(l + 1) * (long)ne + k];
        }
        for (int a = 0; a < 3; a++) {
          const double *y = L[a];
          double ex[3], ey[3], x0 = 0, y0 = 0, x1 = 0, y1 = 0, dw = 0;
          for (int i = 0; i < 3; i++) {
            int j = (i + 1) % 3;
            ex[i] = y[i] * be[j] - y[j] * be[i]; ey[i] = y[i] * ce[j] - y[j] * ce[i];
            x0 += t0[i] * ex[i] - w0[i] * be[i]; y0 += t0[i] * ey[i] - w0[i] * ce[i];
            x1 += t1[i] * ex[i] - w1[i] * be[i]; y1 += t1[i] * ey[i] - w1[i] * ce[i];
            dw += y[i] * (w1[i] - w0[i]);
          }
          double hz = -dw / h;
          for (int u_ = 0; u_ < 2; u_++) {
            double u = g[u_], o = 1 - u, hx = o * x0 + u * x1, hy = o * y0 + u * y1, B[3], D[6] = {0};
            if (m == 0) { B[0] = MU0 * hx; B[1] = MU0 * hy; B[2] = MU0 * hz; D[0] = D[1] = D[3] = MU0; }
            else {
              double H = sqrt(hx * hx + hy * hy + (m == 2 ? hz * hz : 0)) + 1e-9, bb, d, w;
              steel(H, &bb, &d, &w);
              if (m == 1) { bb = kfe * bb + (1 - kfe) * MU0 * H; d = kfe * d + (1 - kfe) * MU0; }
              double s = bb / H, k = (1 - SOFT) * (d - s) / (H * H);
              B[0] = s * hx; B[1] = s * hy; B[2] = (m == 1 ? muz : s) * hz;
              D[0] = s + k * hx * hx; D[1] = s + k * hy * hy; D[2] = k * hx * hy; D[3] = m == 1 ? muz : s + k * hz * hz;
              if (m == 2) { D[4] = k * hx * hz; D[5] = k * hy * hz; }
            }
            for (int p = 0; p < np; p++) {
              double tx = 0, ty = 0;
              for (int i = 0; i < 3; i++) { double z = o * p0[3 * p + i] + u * p1[3 * p + i]; tx += z * ex[i]; ty += z * ey[i]; }
              lm[p] += vol * (B[0] * tx + B[1] * ty);
              if (p == q) {
                double a0 = D[0] * tx + D[2] * ty, a1 = D[2] * tx + D[1] * ty, a2 = D[4] * tx + D[5] * ty;
                S += vol * (a0 * tx + a1 * ty);
                for (int i = 0; i < 3; i++) { double f0 = vol * (a0 * be[i] + a1 * ce[i]), fz = vol * a2 * y[i] / h; f[i] += f0 * o - fz; f[i + 3] += f0 * u + fz; }
              }
            }
          }
        }
        if (q >= 0) for (int i = 0; i < 6; i++) rr[(l + i / 3) * (long)n2 + v[i % 3]] += f[i];
      }
    free(p0); free(p1);
    if (q >= 0) {
      #pragma omp for schedule(static)
      for (long i = 0; i < nr; i++) { double s = 0; for (int k = 0; k < nth; k++) s += R[k][i]; r[i] = s; }
      free(rr);
    }
  }
  for (int p = 0; p < np; p++) { lam[p] = 0; for (int k = 0; k < nth; k++) lam[p] += Lm[(size_t)k * (np + 8) + p]; }
  free(R); free(Lm);
  return S;
}
