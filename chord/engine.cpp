// Floating dynamics of a virtual tree. Only the root carries empty scalar mass.
// The moving dipoles must never be inverted as individual spatial inertias.
#include <algorithm>
#include <array>
#include <cmath>
namespace {
using V = std::array<double, 3>;
using M = std::array<V, 3>;
constexpr int N = 16, D = 9 + N;
constexpr M identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
V read(const double *p) { return {p[0], p[1], p[2]}; }
M readm(const double *p) { return {read(p), read(p + 3), read(p + 6)}; }
void write(double *p, V v) { std::copy(v.begin(), v.end(), p); }
V operator+(V a, V b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
V operator-(V a, V b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V operator*(V x, double s) { return {x[0] * s, x[1] * s, x[2] * s}; }
double dot(V a, V b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V cross(V a, V b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
V operator*(M A, V b) { return {dot(A[0], b), dot(A[1], b), dot(A[2], b)}; }
M tr(M A) {
  for (int j = 0; j < 3; j++)
    for (int k = 0; k < j; k++)
      std::swap(A[j][k], A[k][j]);
  return A;
}
M operator*(M A, M B) {
  M T = tr(B);
  return {T * A[0], T * A[1], T * A[2]};
}
M turn(V u, double angle) {
  double s = std::sin(angle), c = std::cos(angle);
  M out;
  for (int j = 0; j < 3; j++) {
    V e = identity[j];
    out[j] = e * c + cross(e, u) * s + u * ((1 - c) * u[j]);
  }
  return out;
}
struct Frame {
  M Q, I;
  V e, axis, L, parentArm, arm, anchor, w;
};
struct Robot {
  int n, h, d, order[N], parent[N];
  V origin[N], axis[N], ell[N + 1], p;
  M inertia[N + 1], spin, K, C;
  double mass, drive[N][4];
  Frame f[N + 1];

  // Generalized forces by summing dipole and central spin contributions.
  void inverse(const double *s, const double *v, const double *a,
               double *out) const {
    V lin[N + 1], alpha[N + 1], F[N + 1], T[N + 1];
    for (int k = -1; k < n; k++) {
      int j = k < 0 ? n : order[k];
      auto &b = f[j];
      V w = v ? b.w : V{};
      if (j == n) {
        lin[j] = read(a);
        alpha[j] = read(a + 3);
      } else {
        int i = parent[j];
        V u = v ? f[i].w : V{};
        alpha[j] = alpha[i] + b.axis * a[6 + j] + cross(u, w);
        lin[j] = lin[i] + cross(alpha[i], b.parentArm) -
                 cross(alpha[j], b.arm) + cross(u, cross(u, b.parentArm)) -
                 cross(w, cross(w, b.arm));
      }
      F[j] = cross(alpha[j], b.e) + cross(w, cross(w, b.e));
      if (j == n)
        F[j] = F[j] + lin[j];
      T[j] = cross(b.L, F[j]) + cross(b.e, lin[j]) + b.I * alpha[j] +
             cross(w, b.I * w);
    }
    if (h >= 0) {
      auto &b = f[h];
      V w = v ? b.w : V{}, x = b.Q * (p + read(s + n));
      V velocity = v ? b.Q * read(v + 6 + n) : V{};
      V acc = lin[h] + cross(alpha[h], x) + cross(w, cross(w, x)) +
              cross(w, velocity) * 2 + b.Q * read(a + 6 + n);
      M I = b.Q * spin * tr(b.Q);
      F[h] = F[h] + acc * mass;
      T[h] = T[h] + cross(b.L + x, acc * mass) + I * alpha[h] + cross(w, I * w);
      write(out + n + 6, tr(b.Q) * acc * mass);
    }
    for (int k = n - 1; k >= 0; k--) {
      int j = order[k], i = parent[j];
      out[j + 6] = dot(f[j].axis, T[j] - cross(f[j].anchor, F[j])) +
                   drive[j][2] * a[6 + j];
      F[i] = F[i] + F[j];
      T[i] = T[i] + T[j];
    }
    write(out, F[n]);
    write(out + 3, T[n]);
  }

  // v[3:6] stores angular velocity. Translation and attitude do not enter
  // the force calculation in a free, uniform, zero-gravity world.
  void frames(const double *s, const double *v) {
    for (int k = -1; k < n; k++) {
      int j = k < 0 ? n : order[k];
      auto &b = f[j];
      if (j == n) {
        b.Q = identity;
        b.L = {};
        b.w = read(v + 3);
      } else {
        auto &a = f[parent[j]];
        b.Q = a.Q * turn(axis[j], s[j]);
        b.axis = a.Q * axis[j];
        b.parentArm = a.Q * origin[j];
        b.arm = b.Q * origin[j];
        b.anchor = a.L + b.parentArm;
        b.L = b.anchor - b.arm;
        b.w = a.w + b.axis * v[j + 6];
      }
      b.I = b.Q * inertia[j] * tr(b.Q);
      b.e = b.Q * ell[j];
    }
  }
  bool acceleration(const double *s, const double *v, const double *act,
                    double *dv) {
    double q[D] = {}, rhs[D], A[D][D];
    frames(s, v);
    inverse(s, v, q, rhs);
    for (int i = 0; i < d; i++)
      rhs[i] = -rhs[i];
    for (int i = 0; i < n; i++)
      rhs[6 + i] += drive[i][0] * (act[i] - s[i]) - drive[i][1] * v[6 + i];
    if (h >= 0)
      write(rhs + 6 + n,
            read(rhs + 6 + n) - K * read(s + n) - C * read(v + 6 + n));
    for (int i = 0; i < d; i++) {
      q[i] = 1;
      inverse(s, nullptr, q, A[i]);
      q[i] = 0;
    }
    // A is symmetric. Factor it only after assembling the entire tree.
    for (int i = 0; i < d; i++) {
      double x = A[i][i];
      for (int k = 0; k < i; k++)
        x -= A[i][k] * A[i][k];
      if (!(x > 1.e-10))
        return false;
      A[i][i] = std::sqrt(x);
      for (int j = i + 1; j < d; j++) {
        x = A[j][i];
        for (int k = 0; k < i; k++)
          x -= A[j][k] * A[i][k];
        A[j][i] = x / A[i][i];
      }
      for (int k = 0; k < i; k++)
        rhs[i] -= A[i][k] * rhs[k];
      rhs[i] /= A[i][i];
    }
    for (int i = d - 1; i >= 0; i--) {
      double x = rhs[i];
      for (int k = i + 1; k < d; k++)
        x -= A[k][i] * dv[k];
      dv[i] = x / A[i][i];
    }
    return true;
  }
};
} // namespace

// Inputs are contiguous doubles. Initial shape, angular & shape rates,
// actuator states. Output has shape, rotation vector increment, then rates.
extern "C" int simulate(int n, int h, int count, double dt, const double *data,
                        const double *init, const double *tape, double *out) {
  if (n < 1 || n > N || h >= n || h < -1)
    return -1;
  Robot r{};
  r.n = n;
  r.h = h;
  r.d = n + 6 + (h >= 0 ? 3 : 0);
  int m = r.d - 6;
  for (int j = 0; j < n; j++) {
    if (!(data[0] >= 0 && data[0] < n && data[1] >= 0 && data[1] <= n))
      return -1;
    r.order[j] = int(*data++);
    r.parent[j] = int(*data++);
    r.origin[j] = read(data);
    r.axis[j] = read(data + 3);
    data += 6;
    for (auto &x : r.drive[j])
      x = *data++;
  }
  for (int j = 0; j <= n; j++) {
    r.ell[j] = read(data);
    r.inertia[j] = readm(data + 3);
    data += 12;
  }
  if (h >= 0) {
    r.mass = *data++;
    r.p = read(data);
    r.spin = readm(data + 3);
    r.K = readm(data + 12);
    r.C = readm(data + 21);
  }
  double s[D] = {}, v[D] = {}, act[N] = {};
  std::copy_n(init, m, s);
  std::copy_n(init + m, m + 3, v + 3);
  std::copy_n(init + 2 * m + 3, n, act);
  for (int t = 0; t < count; t++, tape += n) {
    double ds[D] = {}, dv[D] = {}, a[D] = {}, rate[D] = {}, s1[D] = {},
           v1[D] = {};
    for (int k = 0; k < 4; k++) {
      double step = k == 0 ? 0 : (k == 3 ? dt : dt * .5);
      double w = (k == 0 || k == 3) ? dt / 6 : dt / 3;
      for (int j = 0; j < m; j++)
        s1[j] = s[j] + step * rate[6 + j];
      for (int j = 3; j < r.d; j++)
        v1[j] = v[j] + step * a[j];
      double u[N];
      for (int j = 0; j < n; j++)
        u[j] = tape[j] + (act[j] - tape[j]) * std::exp(-step / r.drive[j][3]);
      if (!r.acceleration(s1, v1, u, a))
        return t + 1;
      for (int j = 3; j < r.d; j++) {
        rate[j] = v1[j];
        ds[j] += w * v1[j];
        dv[j] += w * a[j];
      }
    }
    for (int j = 0; j < n; j++)
      act[j] = tape[j] + (act[j] - tape[j]) * std::exp(-dt / r.drive[j][3]);
    for (int j = 0; j < m; j++)
      *out++ = (s[j] += ds[j + 6]);
    for (int j = 3; j < 6; j++)
      *out++ = ds[j];
    for (int j = 3; j < r.d; j++) {
      v[j] += dv[j];
      if (!std::isfinite(v[j]) || std::abs(v[j]) > 1.e4)
        return t + 1;
      *out++ = v[j];
    }
  }
  return 0;
}
