// Tangent coefficients for the free, unloaded tree only. This translation
// unit includes Chord so we use the same virtual bodies and inertia convention.
#include "../chord/engine.cpp"

extern "C" int linear(int n, int count, const double *data, const double *rows,
                      double *out) {
  if (n < 1 || n > N || count < 1)
    return -1;
  Robot r{};
  r.n = n;
  r.h = -1;
  r.d = 6 + n;
  const int d = r.d;
  bool seen[N + 1] = {};
  seen[n] = true;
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
  for (int i = 0; i < n; i++) {
    int j = r.order[i];
    if (seen[j] || !seen[r.parent[j]])
      return -1;
    seen[j] = true;
  }
  for (int j = 0; j <= n; j++) {
    r.ell[j] = read(data);
    r.inertia[j] = readm(data + 3);
    data += 12;
  }
  for (int t = 0; t < count; t++, rows += 3 * n + 3, out += 4 * d * d) {
    double *mass = out, *C = mass + d * d, *K = C + d * d, *P = K + d * d;
    double s[D] = {}, v[D] = {}, a[D] = {}, unit[D] = {};
    std::copy_n(rows, n, s);
    std::copy_n(rows + n, n + 3, v + 3);
    if (!r.acceleration(s, v, rows + 2 * n + 3, a))
      return t + 1;
    double baseline[D], momentum[D], tmp[D];
    r.inverse(s, v, a, baseline);
    // Set translation so total linear momentum vanishes.
    r.inverse(s, nullptr, v, momentum);
    for (int i = 0; i < 3; i++)
      v[i] = -momentum[i];
    r.inverse(s, nullptr, v, momentum);
    for (int j = 0; j < d; j++) {
      unit[j] = 1;
      r.inverse(s, nullptr, unit, tmp);
      unit[j] = 0;
      for (int i = 0; i < d; i++)
        mass[i * d + j] = tmp[i];
    }
    const double eps = 1.e-6;
    for (int j = 3; j < d; j++) {
      v[j] += eps;
      r.frames(s, v);
      r.inverse(s, v, a, tmp);
      v[j] -= eps;
      for (int i = 0; i < d; i++)
        C[i * d + j] = (tmp[i] - baseline[i]) / eps;
      if (j < 6)
        continue;
      s[j - 6] += eps;
      r.frames(s, v);
      r.inverse(s, v, a, tmp);
      for (int i = 0; i < d; i++)
        K[i * d + j] = (tmp[i] - baseline[i]) / eps;
      r.inverse(s, nullptr, v, tmp);
      for (int i = 0; i < 6; i++)
        P[i * d + j] = (tmp[i] - momentum[i]) / eps;
      s[j - 6] -= eps;
      K[j * d + j] += r.drive[j - 6][0];
      C[j * d + j] += r.drive[j - 6][1];
    }
  }
  return 0;
}
