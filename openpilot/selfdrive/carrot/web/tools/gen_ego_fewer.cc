// The heavy part of ego_shape.py: gen_ego_fewer <in> <out> <tolerance m> merges corners as long as the surface stays where it is.
// in, out: int32 corners, triangles; float32 xyz; int32 a, b, c.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <queue>
#include <set>
#include <vector>

struct V { double x, y, z; };
static V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V operator*(V a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(V a) { return std::sqrt(dot(a, a)); }
struct T { int a, b, c; };
static const double EDGE = 6;     // how much more an open edge counts

// Garland and Heckbert: the squared distances to the planes around a corner.
struct Quadric {
  double a[10] = {}, weight = 0;
  void plane(V n, double d, double k) {
    double p[4] = {n.x, n.y, n.z, d};
    int q = 0;
    for (int i = 0; i < 4; i++) for (int j = i; j < 4; j++) a[q++] += k * p[i] * p[j];
    weight += k;
  }
  void add(const Quadric &o) { for (int i = 0; i < 10; i++) a[i] += o.a[i]; weight += o.weight; }
  double at(V p) const {
    return std::max(0., a[0] * p.x * p.x + 2 * a[1] * p.x * p.y + 2 * a[2] * p.x * p.z + 2 * a[3] * p.x + a[4] * p.y * p.y + 2 * a[5] * p.y * p.z +
                        2 * a[6] * p.y + a[7] * p.z * p.z + 2 * a[8] * p.z + a[9]);
  }
  bool best(V &p) const {
    const V c0 = {a[0], a[1], a[2]}, c1 = {a[1], a[4], a[5]}, c2 = {a[2], a[5], a[7]}, b = {-a[3], -a[6], -a[8]};
    double d = dot(c0, cross(c1, c2));
    if (std::fabs(d) < 1e-4 * weight * weight * weight) return false;
    p = {dot(b, cross(c1, c2)) / d, dot(c0, cross(b, c2)) / d, dot(c0, cross(c1, b)) / d};
    return true;
  }
};
struct Merge { double cost; int a, b, stamp_a, stamp_b; V place; bool operator<(const Merge &o) const { return cost > o.cost; } };

static void simplify(std::vector<V> &v, std::vector<T> &t, double error) {
  std::vector<Quadric> quadric(v.size());
  std::vector<std::vector<int>> at(v.size());
  std::vector<char> dead(t.size(), 0);
  std::vector<int> stamp(v.size(), 0);
  std::vector<V> faced(t.size());
  std::map<std::pair<int, int>, int> edges;
  for (size_t i = 0; i < t.size(); i++) {
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    double area = len(n);
    if (area < 1e-12) {                                    // flat, but there would be a hole without it
      for (int e = 0; e < 3; e++) { at[k[e]].push_back(i); if (k[e] != k[(e + 1) % 3]) edges[std::minmax(k[e], k[(e + 1) % 3])]++; }
      continue;
    }
    n = faced[i] = n * (1 / area);
    for (int e = 0; e < 3; e++) {
      quadric[k[e]].plane(n, -dot(n, v[k[0]]), area / 6);
      at[k[e]].push_back(i);
      edges[std::minmax(k[e], k[(e + 1) % 3])]++;
    }
  }
  for (size_t i = 0; i < t.size(); i++) if (!dead[i]) {    // open edges stay where they are
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    if (len(n) < 1e-12) continue;
    n = n * (1 / len(n));
    for (int e = 0; e < 3; e++) {
      int a = k[e], b = k[(e + 1) % 3];
      V s = v[b] - v[a];
      double l = len(s);
      if (edges[std::minmax(a, b)] != 1 || l < 1e-9) continue;
      V m = cross(s * (1 / l), n);
      for (int q : {a, b}) {
        quadric[q].plane(m, -dot(m, v[a]), l * l * .5 * EDGE);
        quadric[q].weight -= l * l * .5 * (EDGE - 1);
      }
    }
  }
  std::priority_queue<Merge> queue;
  auto push = [&](int a, int b) {
    Quadric sum = quadric[a];
    sum.add(quadric[b]);
    V places[4] = {v[a], v[b], (v[a] + v[b]) * .5}, place = v[a], p;
    int n = 3;
    if (sum.best(p) && len(p - places[2]) < len(v[a] - v[b])) places[n++] = p;
    double cost = 1e30;
    for (int i = 0; i < n; i++) if (double e = sum.at(places[i]) / std::max(sum.weight, 1e-12); e < cost) { cost = e; place = places[i]; }
    queue.push({cost + 1e-9 * len(v[a] - v[b]), a, b, stamp[a], stamp[b], place});
  };
  for (auto &e : edges) push(e.first.first, e.first.second);
  while (!queue.empty()) {
    Merge m = queue.top();
    queue.pop();
    if (stamp[m.a] != m.stamp_a || stamp[m.b] != m.stamp_b) continue;
    if (m.cost > error * error) break;
    bool folds = false;
    std::set<int> near_a, near_b;
    for (int s : {m.a, m.b}) for (int i : at[s]) {
      if (dead[i]) continue;
      int k[3] = {t[i].a, t[i].b, t[i].c};
      for (int x : k) (s == m.a ? near_a : near_b).insert(x);
      auto has = [&](int q) { return k[0] == q || k[1] == q || k[2] == q; };
      if (folds || (has(m.a) && has(m.b))) continue;
      V now[3], then[3];
      for (int x = 0; x < 3; x++) { now[x] = v[k[x]]; then[x] = k[x] == m.a || k[x] == m.b ? m.place : now[x]; }
      V n = cross(now[1] - now[0], now[2] - now[0]), o = cross(then[1] - then[0], then[2] - then[0]);
      if (len(faced[i]) < .5) continue;
      double most = std::max({len(then[1] - then[0]), len(then[2] - then[1]), len(then[0] - then[2])});
      double was = std::max({len(now[1] - now[0]), len(now[2] - now[1]), len(now[0] - now[2])});
      folds = dot(n, o) < .5 * len(n) * len(o) || dot(faced[i], o) < .3 * len(o) || len(o) < 1e-10 ||
              (len(o) < .03 * most * most && len(o) * was * was < len(n) * most * most);      // nor into a splinter
    }
    int shared = 0;
    for (int x : near_a) shared += x != m.a && x != m.b && near_b.count(x);
    if (folds || shared > 2) continue;
    v[m.a] = m.place;
    quadric[m.a].add(quadric[m.b]);
    stamp[m.a]++;
    stamp[m.b] = -1000000000;
    for (int i : at[m.b]) {
      if (dead[i]) continue;
      if (t[i].a == m.a || t[i].b == m.a || t[i].c == m.a) { dead[i] = 1; continue; }
      for (int *x : {&t[i].a, &t[i].b, &t[i].c}) if (*x == m.b) *x = m.a;
      at[m.a].push_back(i);
    }
    at[m.b].clear();
    std::set<int> around;
    std::vector<int> left;
    for (int i : at[m.a]) if (!dead[i]) {
      left.push_back(i);
      for (int x : {t[i].a, t[i].b, t[i].c}) if (x != m.a) around.insert(x);
    }
    at[m.a] = left;
    for (int x : around) push(std::min(x, m.a), std::max(x, m.a));
  }
  std::vector<T> out;
  for (size_t i = 0; i < t.size(); i++) if (!dead[i]) out.push_back(t[i]);
  t = out;
}

int main(int argc, char **argv) {
  FILE *file = argc == 4 ? std::fopen(argv[1], "rb") : nullptr;
  int head[2];
  if (!file || std::fread(head, 4, 2, file) != 2) return 1;
  std::vector<float> raw(head[0] * 3);
  std::vector<T> t(head[1]);
  if (std::fread(raw.data(), 4, raw.size(), file) != raw.size() || std::fread(t.data(), 12, t.size(), file) != t.size()) return 1;
  std::fclose(file);
  std::vector<V> v(head[0]);
  for (size_t i = 0; i < v.size(); i++) v[i] = {raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]};
  simplify(v, t, std::atof(argv[3]));
  for (size_t i = 0; i < v.size(); i++) { raw[3 * i] = v[i].x; raw[3 * i + 1] = v[i].y; raw[3 * i + 2] = v[i].z; }
  head[1] = t.size();
  file = std::fopen(argv[2], "wb");
  if (!file) return 1;
  std::fwrite(head, 4, 2, file);
  std::fwrite(raw.data(), 4, raw.size(), file);
  std::fwrite(t.data(), 12, t.size(), file);
  return std::fclose(file) ? 1 : 0;
}
