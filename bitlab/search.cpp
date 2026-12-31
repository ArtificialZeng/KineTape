#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <vector>
// Offline policy compiler for this fixed 65-label problem.
// A limited-width ordered search. Failure is NOT an impossibility proof.
// A returned tree is independently checked by check.py.
#include <stdexcept>
using namespace std;
using U = __uint128_t;
using L = unsigned long long;
const U M = (U(1) << 65) - 1;
constexpr int E = 4;
int pc(U a) { return __builtin_popcountll(a) + int(a >> 64); }
// s[i] is the mask of hypotheses with i errors still allowed.
struct State {
  array<U, E> s;
  bool operator==(const State &x) const { return x.s == s; }
  State child(U yes) const {
    return {{(s[0] & yes) | (s[1] & ~yes), (s[1] & yes) | (s[2] & ~yes),
             (s[2] & yes) | (s[3] & ~yes), s[3] & yes}};
  }
  U support() const { return s[0] | s[1] | s[2] | s[3]; }
};
struct Hash {
  size_t operator()(const State &a) const {
    size_t v = 0;
    for (auto x : a.s)
      v = (v * 3432918353u) ^ (size_t(x) + (size_t(x >> 64) * 918317));
    return v;
  }
};
struct Test {
  int k, i;
  U mask;
};
struct Option {
  double score;
  int id;
  int diff;
  bool operator<(const Option &r) const {
    return score < r.score || (score == r.score && id < r.id);
  }
};
vector<Test> tests;
constexpr int stages = 24, top = 11;
constexpr double pen = 4;
int counts[25] = {};
L calls = 0;
int B[25][E];
int weight(State a, int d) {
  int x = 0;
  for (int i = 0; i < E; i++)
    x += pc(a.s[i]) * B[d][i];
  return x;
}
struct Node {
  int id, l, r;
};
vector<Node> nodes;
unordered_map<State, int, Hash> fail[24];
unordered_map<State, pair<int, int>, Hash> success[24];
using K = array<int, E>;
unordered_map<int, bool> can[24];
// Necessary unrestricted feasibility test for small remaining depths.
bool allowed(K s, int d) {
  int w = 0, m = 0, e = 0, key = 0;
  for (int i = 0; i < E; i++) {
    m += s[i];
    w += s[i] * B[d][i];
    key = key * 66 + s[i];
    e += i * s[i];
  }
  if (m <= 1)
    return true;
  if (w > (1 << d))
    return false;
  if (e == 0)
    return true;
  if (m == 2)
    return d > e;
  if (d > 9)
    return true;
  auto q = can[d].find(key);
  if (q != can[d].end())
    return q->second;
  K x;
  for (x[3] = 0; x[3] <= s[3]; x[3]++)
    for (x[2] = 0; x[2] <= s[2]; x[2]++)
      for (x[1] = 0; x[1] <= s[1]; x[1]++)
        for (x[0] = 0; x[0] <= s[0]; x[0]++) {
          K l{}, r{};
          int t = 0;
          for (int i = 0; i < E; i++) {
            l[i] = x[i] + (i < 3 ? s[i + 1] - x[i + 1] : 0);
            r[i] = s[i] - x[i] + (i < 3 ? x[i + 1] : 0);
            t += l[i] * B[d - 1][i];
          }
          if (max(t, w - t) <= (1 << (d - 1)) && allowed(l, d - 1) &&
              allowed(r, d - 1))
            return can[d][key] = true;
        }
  return can[d][key] = false;
}
bool shape(State s, int d) {
  return allowed({pc(s.s[0]), pc(s.s[1]), pc(s.s[2]), pc(s.s[3])}, d);
}
// Search earlier, balanced splits first. t is the earliest remaining slot.
// Memoize the latest usable success and earliest failed suffix.
int go(State s, int d, int t) {
  calls++;
  U u = s.support();
  int n = pc(u);
  if (n <= 1)
    return n == 0 ? -1 : (L(u) ? -2 - __builtin_ctzll(L(u)) : -66);
  if (t + d > stages || !shape(s, d))
    return 0;
  auto old = fail[d].find(s);
  if (old != fail[d].end() && old->second <= t)
    return 0;
  auto good = success[d].find(s);
  if (good != success[d].end() && good->second.first >= t)
    return good->second.second;
  if (++counts[d] > 1200000) {
    for (int i = 0; i < 20; ++i)
      cerr << counts[i] << " ";
    cerr << "\n";
    exit(3);
  }
  int w = weight(s, d);
  vector<Option> opts;
  vector<U> seen;
  for (auto it = lower_bound(tests.begin(), tests.end(), t,
                             [](Test a, int x) { return a.k < x; });
       it != tests.end() && it->k <= stages - d; ++it) {
    if (opts.size() >= 60 && it->k >= t + pen)
      break;
    U v = min(it->mask & u, ~it->mask & u);
    if (v == 0)
      continue;
    int diff = 2 * weight(s.child(it->mask), d - 1) - w;
    if (w + abs(diff) > (1 << d))
      continue;
    if (find(seen.begin(), seen.end(), v) != seen.end())
      continue;
    seen.push_back(v);
    if (!shape(s.child(it->mask), d - 1) || !shape(s.child(~it->mask), d - 1))
      continue;
    opts.push_back({it->k + pen * abs(diff) / w, it->i, diff});
  }
  sort(opts.begin(), opts.end());
  int num = 0;
  for (auto opt : opts) {
    if (++num > top)
      break;
    auto a = tests[opt.id];
    U mask = opt.diff > 0 ? a.mask : ~a.mask;
    int l = go(s.child(mask), d - 1, a.k + 1);
    if (!l)
      continue;
    int r = go(s.child(~mask), d - 1, a.k + 1);
    if (!r)
      continue;
    if (opt.diff > 0)
      swap(l, r);
    nodes.push_back({a.i, l, r});
    success[d][s] = {a.k, int(nodes.size())};
    return nodes.size();
  }
  fail[d][s] = t;
  return 0;
}
void dump(int b, ofstream &o) {
  if (b < 0) {
    o << -b - 2;
    return;
  }
  auto x = nodes[b - 1];
  o << "[" << x.id << ",";
  dump(x.l, o);
  o << ",";
  dump(x.r, o);
  o << "]";
}
int main(int argc, char **argv) {

  if (argc != 4)
    return 2;
  int e = stoi(argv[2]);
  if (e < 0 || e >= E)
    return 2;
  int d = 7 + 3 * e;
  for (int j = 0; j < E; ++j)
    B[0][j] = 1;
  for (int i = 1; i < 25; i++)
    for (int j = 0; j < E; j++)
      B[i][j] = B[i - 1][j] + (j ? B[i - 1][j - 1] : 0);
  ifstream f(argv[1]);
  int slot;
  L a, b;
  while (f >> slot >> a >> b)
    tests.push_back({slot, int(tests.size()), a + (U(b) << 64)});
  State s{};
  s.s[e] = M;
  int ans = go(s, d, 0);
  if (!ans)
    return 1;
  ofstream out(argv[3]);
  dump(ans, out);
  return out ? 0 : 2;
}
