// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: CERN-OHL-P-2.0

// Lays tracks on the two outer layers of the board. router.py compiles it, writes its input and reads its output.
//
// Every net is laid by itself on a fine grid. A place that another net uses too is not closed, it only costs more, and
// the price rises from pass to pass until no two nets want the same place. The method is known as negotiated
// congestion.
//
//   router INPUT OUTPUT [passes]
//
// Input, one thing per line, lengths in mm:
//   board WIDTH HEIGHT STEP                       the grid has a point every STEP
//   class WIDTH                                   width of the tracks of a class. First the classes of nets, then once
//                                                 more the same classes for pads
//   gap CLASS CLASS DISTANCE                      distance that two classes keep
//   net NAME CLASS STITCH N X Y ...               N corners of the inner area that a via of this net reaches, 0: none.
//                                                 STITCH 1: spread vias of this net over the board
//   shape NET LAYERS CLASS ROLE KIND N VALUES ... copper that is there already. Layers: 1 front, 2 back, 3 both.
//                                                 Role: 0 track, 1 pad for a surface part, 2 pad or via with a hole.
//                                                 Kind: 0 rectangle x1 y1 x2 y2, 1 line x1 y1 x2 y2 width,
//                                                 2 area x y x y ...
//   closed X Y RADIUS                             a round place without tracks
//   strip X1 Y1 X2 Y2 DISTANCE                    a rectangle without tracks, and the distance to it
// Output: "net layer width x y x y ..." for a track, "net via x y" for a via.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <string>
#include <vector>
using namespace std;

const double VIA = 0.3, EDGE = 1.0;                 // radius of a via, distance of tracks from the edge of the board
const double VIA_PRICE = 25, FRONT = 1.15, BACK = 1.0, BEND = 1.2, CLOSE = 0.5, SPARE = 0.15;
const int NOBODY = -1, CLOSED = -2;                 // who may use a point: one net, everybody, or no net

struct Shape {
    int net, layers, kind, role, form, piece = 0;
    vector<double> v;
};
struct Net {
    string name;
    int kind, stitch;
    vector<double> plane;
    int pieces = 0;
};
struct Node { int x, y, layer; };
using Path = vector<Node>;

double width, height, step;
int nx, ny, points, kinds;                          // size of the grid, number of classes of nets
vector<double> track;                               // width per class
vector<vector<double>> gap;                         // distance between two classes
vector<Net> nets;
vector<Shape> shapes;
struct Closed { double x1, y1, x2, y2, radius; };
vector<Closed> closed;

vector<vector<int>> owner, near_owner, via_owner;   // [class * 2 + layer][point] and [class][point]
vector<vector<unsigned short>> used, via_used;      // how many nets run so close that this point is taken
vector<vector<float>> past;                         // [layer][point]: how often nets fought for the point so far
vector<char> no_via;                                // too close to a pad
vector<vector<Path>> paths;                         // [net]

int at(int x, int y) { return y * nx + x; }

double to_line(double x, double y, double ax, double ay, double bx, double by) {
    double dx = bx - ax, dy = by - ay, l = dx * dx + dy * dy;
    double t = l > 0 ? clamp(((x - ax) * dx + (y - ay) * dy) / l, 0.0, 1.0) : 0;
    return hypot(x - ax - t * dx, y - ay - t * dy);
}

double to_border(const vector<double>& v, double x, double y) {
    double d = 1e9;
    for (size_t a = 0, b = v.size() - 2; a < v.size(); b = a, a += 2)
        d = min(d, to_line(x, y, v[a], v[a + 1], v[b], v[b + 1]));
    return d;
}

bool inside(const vector<double>& v, double x, double y) {
    bool in = false;
    for (size_t a = 0, b = v.size() - 2; a < v.size(); b = a, a += 2)
        if ((v[a + 1] > y) != (v[b + 1] > y) && x < (v[b] - v[a]) * (y - v[a + 1]) / (v[b + 1] - v[a + 1]) + v[a])
            in = !in;
    return in;
}

double to_box(double x, double y, double x1, double y1, double x2, double y2) {
    return hypot(max({x1 - x, 0.0, x - x2}), max({y1 - y, 0.0, y - y2}));
}

double distance(const Shape& s, double x, double y) {
    if (s.form == 0) return to_box(x, y, s.v[0], s.v[1], s.v[2], s.v[3]);
    if (s.form == 1) return max(0.0, to_line(x, y, s.v[0], s.v[1], s.v[2], s.v[3]) - s.v[4] / 2);
    return inside(s.v, x, y) ? 0 : to_border(s.v, x, y);
}

Closed bounds(const Shape& s) {
    Closed b{1e9, 1e9, -1e9, -1e9, 0};
    double r = s.form == 1 ? s.v[4] / 2 : 0;
    for (size_t k = 0; k + 1 < s.v.size(); k += 2) {
        b.x1 = min(b.x1, s.v[k] - r), b.x2 = max(b.x2, s.v[k] + r);
        b.y1 = min(b.y1, s.v[k + 1] - r), b.y2 = max(b.y2, s.v[k + 1] + r);
    }
    return b;
}

// Calls `what` for every point of the grid that is at most r away from a rectangle.
template <class F> void around(const Closed& b, double r, F what) {
    int x1 = max(0.0, ceil((b.x1 - r) / step)), x2 = min(nx - 1.0, floor((b.x2 + r) / step));
    int y1 = max(0.0, ceil((b.y1 - r) / step)), y2 = min(ny - 1.0, floor((b.y2 + r) / step));
    for (int y = y1; y <= y2; y++)
        for (int x = x1; x <= x2; x++) what(x, y);
}

void claim(int& point, int net) { point = point == NOBODY || point == net ? net : CLOSED; }

// Whether a via at this point lands well inside the inner area of its net.
bool in_plane(int net, int x, int y) {
    auto& v = nets[net].plane;
    return inside(v, x * step, y * step) && to_border(v, x * step, y * step) > 0.5;
}

// The points of the grid less than r away from a point.
const vector<pair<int, int>>& disc(double r) {
    static map<int, vector<pair<int, int>>> discs;
    auto& d = discs[lround(r * 1000)];
    if (d.empty())
        for (int n = r / step + 1, y = -n; y <= n; y++)
            for (int x = -n; x <= n; x++)
                if (hypot(x * step, y * step) < r - 1e-6) d.push_back({x, y});
    return d;
}

void mark(vector<unsigned short>& map, const Node& n, double r, int sign) {
    for (auto [dx, dy] : disc(r))
        if (int x = n.x + dx, y = n.y + dy; x >= 0 && y >= 0 && x < nx && y < ny) map[at(x, y)] += sign;
}

// Says to the others what the paths of a net take, or gives it back (sign -1).
void take(int net, int sign) {
    int mine = nets[net].kind;
    auto one = [&](const Node& n, bool via) {
        double half = via ? VIA : track[mine] / 2;
        for (int k = 0; k < kinds; k++) {
            for (int layer = 0; layer < 2; layer++)
                if (via || layer == n.layer) mark(used[k * 2 + layer], n, half + gap[k][mine] + track[k] / 2, sign);
            mark(via_used[k], n, max(half + gap[k][mine] + VIA, via ? 2 * VIA + 0.02 : 0), sign);
        }
    };
    for (auto& p : paths[net])
        for (size_t i = 0; i < p.size(); i++) {
            one(p[i], false);
            if (i && p[i - 1].layer != p[i].layer) one(p[i], true);
        }
}

// The way from one of the points `from` to a point for which `there` says yes, or to a via in the net's inner area.
bool find(int net, const vector<int>& from, function<bool(int)> there, bool to_plane, const Closed& goal,
          double price) {
    static vector<float> cost(2 * points + 1);
    static vector<int> before(2 * points + 1), seen(2 * points + 1, 0);
    static int round = 0;
    static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1}, DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    const int plane = 2 * points, k = nets[net].kind;
    round++;
    priority_queue<pair<float, int>, vector<pair<float, int>>, greater<>> next;
    auto rest = [&](int node) {                     // never more than what is really left
        if (to_plane) return 0.0;
        int x = node % points % nx, y = node % points / nx;
        double dx = max({goal.x1 - x, 0.0, x - goal.x2}), dy = max({goal.y1 - y, 0.0, y - goal.y2});
        return (max(dx, dy) + 0.4142 * min(dx, dy)) * 0.999;
    };
    auto visit = [&](int node, double c, int last) {
        if (seen[node] == round && c >= cost[node] - 1e-4) return;
        seen[node] = round, cost[node] = c, before[node] = last;
        next.push({float(c + (node == plane ? 0 : rest(node))), node});
    };
    for (int node : from) visit(node, 0, -1);
    int end = -1;
    while (!next.empty()) {
        auto [total, node] = next.top();
        next.pop();
        if (node == plane || (!to_plane && there(node))) { end = node; break; }
        double c = cost[node];
        if (total > c + rest(node) + 1e-3) continue;
        int layer = node / points, p = node % points, x = p % nx, y = p / nx, way = -1;
        if (int b = before[node]; b >= 0 && b / points == layer)
            for (int d = 0; d < 8; d++)
                if (x - b % points % nx == DX[d] && y - b % points / nx == DY[d]) way = d;
        for (int d = 0; d < 8; d++) {
            int a = x + DX[d], b = y + DY[d], turn = way < 0 ? 0 : min(abs(d - way), 8 - abs(d - way));
            if (a < 0 || b < 0 || a >= nx || b >= ny || turn > 2) continue;
            int q = at(a, b), who = owner[k * 2 + layer][q], close = near_owner[k * 2 + layer][q];
            if (who != NOBODY && who != net) continue;
            double more = (d & 1 ? 1.4142 : 1) * (layer ? BACK : FRONT) + (turn == 2 ? 2.5 : turn) * BEND
                          + past[layer][q];
            if (close != NOBODY && close != net) more += CLOSE;
            if (used[k * 2 + layer][q]) more += price;
            visit(layer * points + q, c + more, node);
        }
        if (int who = via_owner[k][p]; no_via[p] || (who != NOBODY && who != net)) continue;
        double through = c + VIA_PRICE + (via_used[k][p] ? 3 * price : 0) + past[0][p] + past[1][p];
        if (to_plane) {
            if (in_plane(net, x, y)) visit(plane, through, node);
        } else if (int who = owner[k * 2 + 1 - layer][p]; who == NOBODY || who == net)
            visit((1 - layer) * points + p, through, node);
    }
    if (end < 0) return false;
    Path way;
    if (end == plane) {
        end = before[end];
        way.push_back({end % points % nx, end % points / nx, 1 - end / points});
    }
    for (int n = end; n >= 0; n = before[n]) way.push_back({n % points % nx, n % points / nx, n / points});
    reverse(way.begin(), way.end());
    paths[net].push_back(way);
    return true;
}

// The points of the grid at which a track may start on a shape.
vector<int> starts(const Shape& s) {
    double half = track[nets[s.net].kind] / 2;
    Closed b = bounds(s);
    double in = min(half, min(b.x2 - b.x1, b.y2 - b.y1) / 2 - 0.02);
    vector<int> free, all;
    around(b, 0, [&](int x, int y) {
        double px = x * step, py = y * step;
        bool ok = s.form == 0 ? px >= b.x1 + in && px <= b.x2 - in && py >= b.y1 + in && py <= b.y2 - in
                : s.form == 1 ? to_line(px, py, s.v[0], s.v[1], s.v[2], s.v[3]) < max(step * 0.71, s.v[4] / 2 - half)
                              : inside(s.v, px, py) && to_border(s.v, px, py) >= half;
        for (int layer = 0; ok && layer < 2; layer++)
            if (s.layers >> layer & 1) {
                all.push_back(layer * points + at(x, y));
                int who = owner[nets[s.net].kind * 2 + layer][at(x, y)];
                if (who == s.net || who == NOBODY) free.push_back(all.back());
            }
    });
    if (all.empty())
        for (int layer = 0; layer < 2; layer++)
            if (s.layers >> layer & 1)
                all.push_back(layer * points + at(lround((b.x1 + b.x2) / 2 / step), lround((b.y1 + b.y2) / 2 / step)));
    return free.empty() ? all : free;
}

// Joins the pieces of a net with each other, or each piece with the inner area.
bool lay(int net, double price) {
    Net& n = nets[net];
    paths[net].clear();
    vector<vector<int>> piece(n.pieces);
    vector<char> done(n.pieces, 0);
    for (auto& s : shapes)
        if (s.net == net) {
            auto more = starts(s);
            piece[s.piece].insert(piece[s.piece].end(), more.begin(), more.end());
            Closed b = bounds(s);
            if (!n.plane.empty() && s.role == 2 && inside(n.plane, (b.x1 + b.x2) / 2, (b.y1 + b.y2) / 2))
                done[s.piece] = 1;
        }
    bool all = true;
    if (!n.plane.empty()) {
        for (int i = 0; i < n.pieces; i++)
            if (!done[i] && !find(net, piece[i], nullptr, true, {}, price)) all = false;
        return all;
    }
    static vector<int> goal(2 * points, 0);
    static int round = 0;
    auto smaller = [](auto& a, auto& b) { return a.size() < b.size(); };
    int first = max_element(piece.begin(), piece.end(), smaller) - piece.begin();
    vector<int> tree = piece[first];
    done[first] = 1;
    for (int left = n.pieces - 1; left; left--) {
        int nearest = -1;
        double best = 1e18;
        for (int i = 0; i < n.pieces; i++)
            for (size_t j = 0; !done[i] && j < tree.size(); j += max<size_t>(1, tree.size() / 400)) {
                int p = piece[i][0] % points, q = tree[j] % points;
                double d = hypot(p % nx - q % nx, p / nx - q / nx);
                if (d < best) best = d, nearest = i;
            }
        done[nearest] = 1;
        round++;
        Closed box{1e9, 1e9, -1e9, -1e9, 0};
        for (int node : piece[nearest]) {
            goal[node] = round;
            double x = node % points % nx, y = node % points / nx;
            box = {min(box.x1, x), min(box.y1, y), max(box.x2, x), max(box.y2, y), 0};
        }
        if (find(net, tree, [&](int node) { return goal[node] == round; }, false, box, price))
            for (auto& p : paths[net].back()) tree.push_back(p.layer * points + at(p.x, p.y));
        else all = false;
        tree.insert(tree.end(), piece[nearest].begin(), piece[nearest].end());
    }
    return all;
}

// Numbers the pieces of every net: shapes that overlap are one piece.
void find_pieces() {
    vector<int> up(shapes.size());
    function<int(int)> top = [&](int i) { return up[i] == i ? i : up[i] = top(up[i]); };
    vector<vector<int>> cover(2, vector<int>(points, -1));
    for (size_t i = 0; i < shapes.size(); i++) {
        up[i] = i;
        around(bounds(shapes[i]), 0, [&](int x, int y) {
            if (distance(shapes[i], x * step, y * step) > 0) return;
            for (int layer = 0; layer < 2; layer++)
                if (shapes[i].layers >> layer & 1) {
                    int& c = cover[layer][at(x, y)];
                    if (c >= 0 && shapes[c].net == shapes[i].net) up[top(i)] = top(c);
                    c = i;
                }
        });
    }
    map<int, int> number;
    for (size_t i = 0; i < shapes.size(); i++) {
        int t = top(i);
        if (!number.count(t)) number[t] = nets[shapes[i].net].pieces++;
        shapes[i].piece = number[t];
    }
}

// Marks the points that the copper on the board, its edge and its holes leave free.
void find_room() {
    owner.assign(2 * kinds, vector<int>(points, NOBODY));
    near_owner = owner;
    via_owner.assign(kinds, vector<int>(points, NOBODY));
    used.assign(2 * kinds, vector<unsigned short>(points, 0));
    via_used.assign(kinds, vector<unsigned short>(points, 0));
    past.assign(2, vector<float>(points, 0));
    no_via.assign(points, 0);
    for (auto& s : shapes) {
        Closed b = bounds(s);
        for (int k = 0; k < kinds; k++) {
            double r = track[k] / 2 + gap[k][s.kind], v = VIA + gap[k][s.kind];
            around(b, max(r + SPARE, v), [&](int x, int y) {
                double d = distance(s, x * step, y * step);
                if (d < v - 1e-6) claim(via_owner[k][at(x, y)], s.net);
                for (int layer = 0; layer < 2; layer++)
                    if (s.layers >> layer & 1) {
                        if (d < r - 1e-6) claim(owner[k * 2 + layer][at(x, y)], s.net);
                        if (d < r + SPARE) claim(near_owner[k * 2 + layer][at(x, y)], s.net);
                    }
            });
        }
        if (s.role)
            around(b, 0.45, [&](int x, int y) {
                if (distance(s, x * step, y * step) < (s.role == 1 ? 0.4 : 0.45)) no_via[at(x, y)] = 1;
            });
    }
    for (int y = 0; y < ny; y++)
        for (int x = 0; x < nx; x++) {
            double px = x * step, py = y * step, d = min({px, py, width - px, height - py}) - EDGE;
            for (auto& c : closed) d = min(d, to_box(px, py, c.x1, c.y1, c.x2, c.y2) - c.radius);
            for (int k = 0; k < kinds; k++) {
                if (d < track[k] / 2 - 1e-6) owner[k * 2][at(x, y)] = owner[k * 2 + 1][at(x, y)] = CLOSED;
                if (d < VIA - 1e-6) via_owner[k][at(x, y)] = CLOSED;
            }
        }
}

// Spreads vias of a net over the board, so that its filled areas on all layers hang together. Then every piece of
// these areas that has no via gets one: else it hangs on a pin or on nothing.
void stitch(int net, double apart) {
    vector<pair<int, int>> have;
    for (auto& s : shapes)
        if (s.net == net && s.role == 2) {
            Closed b = bounds(s);
            have.push_back({lround((b.x1 + b.x2) / 2 / step), lround((b.y1 + b.y2) / 2 / step)});
        }
    for (auto& p : paths[net])
        for (size_t i = 1; i < p.size(); i++)
            if (p[i].layer != p[i - 1].layer) have.push_back({p[i].x, p[i].y});
    int k = nets[net].kind;
    take(net, -1);
    auto put = [&](int x, int y, double far) {          // a via, if it fits and stays that far from the others
        int p = at(x, y);
        if (no_via[p] || via_used[k][p] || (via_owner[k][p] != NOBODY && via_owner[k][p] != net) || !in_plane(net, x, y))
            return false;
        for (auto [a, b] : have)
            if (hypot(x - a, y - b) * step < far) return false;
        have.push_back({x, y});
        paths[net].push_back({{x, y, 0}, {x, y, 1}});
        return true;
    };
    for (int y = 0; y < ny; y += 5)
        for (int x = 0; x < nx; x += 5) put(x, y, apart);
    vector<char> hole(points, 0), pin(points, 0), seen(2 * points, 0);
    for (auto& s : shapes)
        if (s.net == net && s.role == 2 && s.kind < kinds)      // a via that was laid by hand
            hole[at(lround(s.v[0] / step), lround(s.v[1] / step))] = 1;
        else if (s.net == net && s.role == 2)                   // narrow bridges join a pin with the area around it
            around(bounds(s), 0.3, [&](int x, int y) { pin[at(x, y)] |= distance(s, x * step, y * step) < 0.3; });
    for (auto& p : paths[net])
        for (size_t i = 1; i < p.size(); i++)
            if (p[i].layer != p[i - 1].layer) hole[at(p[i].x, p[i].y)] = 1;
    for (int start = 0; start < 2 * points; start++) {
        vector<int> area;
        auto add = [&](int node) {
            int layer = node / points, p = node % points, who = owner[k * 2 + layer][p];
            if (seen[node] || pin[p] || used[k * 2 + layer][p] || (who != NOBODY && who != net)
                || !in_plane(net, p % nx, p / nx)) return;
            seen[node] = 1, area.push_back(node);
        };
        add(start);
        bool tied = false;
        for (size_t i = 0; i < area.size(); i++) {
            int p = area[i] % points, x = p % nx, y = p / nx;
            tied |= hole[p];
            if (x) add(area[i] - 1);
            if (x + 1 < nx) add(area[i] + 1);
            if (y) add(area[i] - nx);
            if (y + 1 < ny) add(area[i] + nx);
        }
        for (size_t i = 0; !tied && area.size() * step * step > 0.5 && i < area.size(); i++) {
            int p = area[i] % points;
            tied = put(p % nx, p / nx, 1);
            if (tied) hole[p] = 1;
        }
    }
    take(net, 1);
}

void read(const char* file) {
    ifstream in(file);
    for (string what; in >> what;) {
        if (what == "board") {
            in >> width >> height >> step;
            nx = lround(width / step) + 1, ny = lround(height / step) + 1, points = nx * ny;
        } else if (what == "class") {
            double w;
            in >> w;
            track.push_back(w);
        } else if (what == "gap") {
            int a, b;
            double d;
            in >> a >> b >> d;
            gap.resize(track.size(), vector<double>(track.size(), 0));
            gap[a][b] = gap[b][a] = d;
        } else if (what == "net") {
            Net n;
            int corners;
            in >> n.name >> n.kind >> n.stitch >> corners;
            n.plane.resize(2 * corners);
            for (auto& v : n.plane) in >> v;
            nets.push_back(n);
        } else if (what == "shape") {
            Shape s;
            int values;
            in >> s.net >> s.layers >> s.kind >> s.role >> s.form >> values;
            s.v.resize(values);
            for (auto& v : s.v) in >> v;
            shapes.push_back(s);
        } else if (what == "closed") {
            Closed c;
            in >> c.x1 >> c.y1 >> c.radius;
            c.x2 = c.x1, c.y2 = c.y1;
            closed.push_back(c);
        } else if (what == "strip") {
            Closed c;
            in >> c.x1 >> c.y1 >> c.x2 >> c.y2 >> c.radius;
            closed.push_back(c);
        }
    }
    kinds = track.size() / 2;
}

void write(const char* file) {
    ofstream out(file);
    double length = 0;
    int vias = 0;
    for (size_t n = 0; n < nets.size(); n++)
        for (auto& p : paths[n])
            for (size_t i = 0; i < p.size();) {
                Path line{p[i]};                    // corners only
                size_t j = i;
                for (; j + 1 < p.size() && p[j + 1].layer == p[i].layer; j++) {
                    auto& c = p[j + 1];
                    if (line.size() > 1) {
                        auto &a = line[line.size() - 2], &b = line.back();
                        if ((b.x - a.x) * (c.y - b.y) == (b.y - a.y) * (c.x - b.x)) line.pop_back();
                    }
                    line.push_back(c);
                }
                if (line.size() > 1) {
                    out << nets[n].name << (p[i].layer ? " B.Cu " : " F.Cu ") << track[nets[n].kind];
                    for (auto& c : line) out << " " << c.x * step << " " << c.y * step;
                    out << "\n";
                    for (size_t q = 1; q < line.size(); q++)
                        length += hypot(line[q].x - line[q - 1].x, line[q].y - line[q - 1].y) * step;
                }
                if (j + 1 < p.size()) {
                    out << nets[n].name << " via " << p[j].x * step << " " << p[j].y * step << "\n";
                    vias++;
                }
                i = j + 1;
            }
    cerr << "length of all tracks " << lround(length) << " mm, " << vias << " vias\n";
}

int main(int count, char** words) {
    read(words[1]);
    int passes = count > 3 ? atoi(words[3]) : 60;
    find_pieces();
    find_room();
    paths.resize(nets.size());
    vector<int> order;
    vector<double> span(nets.size(), -1);
    for (size_t n = 0; n < nets.size(); n++) {
        if (nets[n].pieces < 2 && nets[n].plane.empty()) continue;
        order.push_back(n);
        Closed all{1e9, 1e9, -1e9, -1e9, 0};
        for (auto& s : shapes)
            if (s.net == int(n) && nets[n].plane.empty()) {
                Closed b = bounds(s);
                all = {min(all.x1, b.x1), min(all.y1, b.y1), max(all.x2, b.x2), max(all.y2, b.y2), 0};
                span[n] = all.x2 - all.x1 + all.y2 - all.y1;
            }
    }
    stable_sort(order.begin(), order.end(), [&](int a, int b) { return span[a] < span[b]; });
    mt19937 dice(1);
    vector<char> again(nets.size(), 1);
    vector<char> lost(nets.size(), 0);              // no way to one of its pins: later passes do not change that
    int fights = 1;
    double price = 2;
    for (int pass = 1; pass <= passes && fights; pass++, price = min(price * 1.35, 400.0)) {
        if (pass > 3) shuffle(order.begin(), order.end(), dice);
        for (int n : order)
            if (again[n]) {
                take(n, -1);
                lost[n] = !lay(n, price);
                take(n, 1);
            }
        fights = 0;
        string who;
        vector<pair<int, int>> spots;               // where two nets share a place
        for (int n : order) {
            take(n, -1);
            again[n] = 0;
            int k = nets[n].kind;
            for (auto& p : paths[n])
                for (size_t i = 0; i < p.size(); i++) {
                    int q = at(p[i].x, p[i].y);
                    bool via = i && p[i - 1].layer != p[i].layer && via_used[k][q];
                    if (used[k * 2 + p[i].layer][q]) past[p[i].layer][q] += 1, again[n] = 1;
                    if (via) past[0][q] += 1.5, past[1][q] += 1.5, again[n] = 1;
                    if (via || used[k * 2 + p[i].layer][q]) spots.push_back({p[i].x, p[i].y});
                }
            take(n, 1);
            fights += again[n];
            if (again[n]) who += " " + nets[n].name;
        }
        for (int n : pass > 8 ? order : vector<int>())      // the last ones only find room when their neighbors move
            for (auto& p : paths[n])
                for (auto& c : p)
                    for (auto& [x, y] : spots) again[n] |= abs(c.x - x) * step < 2 && abs(c.y - y) * step < 2;
        cerr << "pass " << pass << ": " << fights << " nets share a place with another" << (fights < 6 ? who : "")
             << "\n";
    }
    for (int n : order)
        if (lost[n]) cerr << "no way for " << nets[n].name << "\n", fights++;
    if (fights) {
        write(words[2]);                            // shows where the room is missing
        return 1;
    }
    for (size_t n = 0; n < nets.size(); n++)
        if (nets[n].stitch) stitch(n, 7);
    write(words[2]);
    return 0;
}
