#include "obstacles.hpp"

namespace dragon {
namespace {

constexpr double kSettled = 1.0;         // s: what was in view for less may be somebody walking by
constexpr int kSeen = 4, kTrusted = 12;   // trust gained by one sight (a scan that looks through costs 1), and the most there is
constexpr double kInFront = 0.2;         // m
constexpr double kLookThrough = 15.0;    // m
constexpr double kBeam = 0.85;           // share of a beam's half-width in which it cannot miss anything
constexpr double kStep = 1.5;            // m, one step of climbing over something
constexpr double kReplan = 0.5;          // s
constexpr double kRetry = 5.0;           // s until another attempt after no way was found; doubles every time
constexpr double kProgress = 0.5;        // m
constexpr double kOtherWay = 2.0;        // m longer than a moment ago: a different way
constexpr double kOtherTime = 60.0;      // s in which at most three different ways are tried before going over it
constexpr double kNodesPerRadius = 2.6;  // clearance / distance between two nodes, but at least one cell
constexpr double kPlanSpare = 0.1;       // m more clearance for planned ways than the safety filter asks for
constexpr double kDirectSlack = 0.25;    // m less for the straight way, which the filter then bends a little
constexpr double kOverSpare = 0.3;       // m more above things that are flown over
constexpr double kTightCost = 1.0;       // extra cost of a way right next to an obstacle; none from 1 m to spare on
constexpr float kNoWay = 0.9e9f;
constexpr double kSame = 0.8;            // of the spacing: nearer than this to a known place the vehicle is at that place ...
constexpr double kSameLevel = 0.3;       // m, ... and as high as it
constexpr double kBeside = 0.6, kBesideLevel = 0.4;  // m beside, above and below the way it has flown that count as flown
constexpr double kJump = 3.0;            // m that no vehicle flies between two steps

Vec2 xy(Vec3 v) { return {v.x, v.y}; }

double distance_to_segment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a, ap = p - a;
    const double len = dot(ab, ab);
    return norm(ap - (len > 1e-12 ? clamp(dot(ap, ab) / len, 0, 1) : 0.0) * ab);
}

int32_t cell_index(double x) { return static_cast<int32_t>(std::floor(x / kCellSize)); }

}  // namespace

// ------------------------------------------------------------------------------------------------ memory

void ObstacleMap::clear() {
    for (int i = 0; i < kMaxCells; ++i) {
        head_[i] = -1;
        cell_[i] = {};
        cell_[i].next = static_cast<int16_t>(i + 1 < kMaxCells ? i + 1 : -1);
    }
    free_ = 0;
    newest_ = oldest_ = -1;
    size_ = 0;
    for (double& t : heard_) t = -kFar;
    flown.clear();
}

int ObstacleMap::bucket(const int32_t* key) {
    const uint32_t h = static_cast<uint32_t>(key[0]) * 73856093u ^ static_cast<uint32_t>(key[1]) * 19349663u ^ static_cast<uint32_t>(key[2]) * 83492791u;
    return static_cast<int>((h ^ h >> 15) % kMaxCells);
}

int ObstacleMap::at(const int32_t* key) const {
    int i = head_[bucket(key)];
    while (i >= 0 && !std::equal(key, key + 3, cell_[i].key)) i = cell_[i].next;
    return i;
}

void ObstacleMap::link(int i) {
    cell_[i].newer = -1;
    cell_[i].older = newest_;
    (newest_ >= 0 ? cell_[newest_].newer : oldest_) = static_cast<int16_t>(i);
    newest_ = static_cast<int16_t>(i);
}

void ObstacleMap::unlink(int i) {
    const Obstacle& c = cell_[i];
    (c.newer >= 0 ? cell_[c.newer].older : newest_) = c.older;
    (c.older >= 0 ? cell_[c.older].newer : oldest_) = c.newer;
}

void ObstacleMap::drop(int i) {
    int16_t* at = &head_[bucket(cell_[i].key)];
    while (*at != i) at = &cell_[*at].next;
    *at = cell_[i].next;
    unlink(i);
    cell_[i].next = free_;
    free_ = static_cast<int16_t>(i);
    --size_;
}

void ObstacleMap::forget(double t, double memory, double brief) {
    for (int i = oldest_, newer; i >= 0; i = newer) {
        const Obstacle& c = cell_[i];
        newer = c.newer;
        if (t - c.seen > (c.seen - c.first >= kSettled ? memory : std::min(memory, brief))) drop(i);
    }
}

void ObstacleMap::add(Vec3 p, double radius, double t, Vec3 vehicle) {
    const double gap = norm(p - vehicle) - radius;
    const int32_t key[3] = {cell_index(p.x), cell_index(p.y), cell_index(p.z)};
    int i = at(key);
    if (i >= 0) {
        if (t < cell_[i].seen) return;
        unlink(i);
        link(i);
        if (t == cell_[i].seen && cell_[i].gap <= gap) return;
        if (t > cell_[i].seen) cell_[i].trust = std::min(cell_[i].trust + kSeen, kTrusted);
    } else {
        if (free_ < 0) drop(oldest_);
        i = free_;
        free_ = cell_[i].next;
        int16_t& head = head_[bucket(key)];
        std::copy(key, key + 3, cell_[i].key);
        cell_[i].next = head;
        cell_[i].first = cell_[i].looked = t;
        cell_[i].trust = kSeen;
        // A wall that the vehicle climbs along is one thing, although each piece of it is in view for a moment only.
        for (int side : {-1, 1}) {
            const int32_t beside[3] = {key[0], key[1], key[2] + side};
            if (const int k = at(beside); k >= 0) cell_[i].first = std::min(cell_[i].first, cell_[k].first);
        }
        head = static_cast<int16_t>(i);
        link(i);
        ++size_;
    }
    cell_[i].pos = p;
    cell_[i].radius = radius;
    cell_[i].seen = t;
    cell_[i].gap = gap;
}

void ObstacleMap::confirm(Vec3 p, double t) {
    const int32_t c[3] = {cell_index(p.x), cell_index(p.y), cell_index(p.z)};
    for (int k = 0; size_ > 0 && k < 27; ++k) {
        const int32_t key[3] = {c[0] + k % 3 - 1, c[1] + k / 3 % 3 - 1, c[2] + k / 9 - 1};
        const int i = at(key);
        if (i < 0 || t <= cell_[i].seen || cell_[i].seen - cell_[i].first < kSettled || norm(cell_[i].pos - p) > kCellSize) continue;
        unlink(i);
        link(i);
        cell_[i].seen = t;
        cell_[i].trust = std::min(cell_[i].trust + kSeen, kTrusted);
    }
}

void ObstacleMap::look_through(Vec3 eye, Vec3 hit, double radius, double t) {
    const double far = norm(hit - eye), end = std::min(far - kInFront, kLookThrough);
    const Vec3 way = (1 / std::max(far, 0.01)) * (hit - eye);
    for (double s = 0.25 * kCellSize; s < end; s += 0.5 * kCellSize) {
        const Vec3 p = eye + s * way;
        const int32_t key[3] = {cell_index(p.x), cell_index(p.y), cell_index(p.z)};
        const int i = at(key);
        if (i < 0 || cell_[i].seen >= t || cell_[i].looked >= t) continue;
        const Vec3 to = cell_[i].pos - eye;
        const double along = dot(to, way);
        if (along <= 0 || along > end || dot(to, to) - along * along > sq(kBeam * radius * along / far)) continue;
        cell_[i].looked = t;
        if (--cell_[i].trust <= 0) drop(i);
    }
}

void ObstacleMap::rebase(Vec3 pivot, Vec3 shift, double turn) {
    const double c = std::cos(turn), s = std::sin(turn);
    for (int16_t& h : head_) h = -1;
    for (int i = newest_; i >= 0; i = cell_[i].older) {
        Obstacle& o = cell_[i];
        const double dx = o.pos.x - pivot.x, dy = o.pos.y - pivot.y;
        o.pos = {pivot.x + c * dx - s * dy + shift.x, pivot.y + s * dx + c * dy + shift.y, o.pos.z + shift.z};
        o.key[0] = cell_index(o.pos.x), o.key[1] = cell_index(o.pos.y), o.key[2] = cell_index(o.pos.z);
        int16_t& head = head_[bucket(o.key)];
        o.next = head;
        head = static_cast<int16_t>(i);
    }
    flown.rebase(pivot, shift, turn);
}

// ------------------------------------------------------------------------------------ where the vehicle has been

void Flown::rebase(Vec3 pivot, Vec3 shift, double turn) {
    const double c = std::cos(turn), s = std::sin(turn);
    const auto move = [&](Vec3& p) {
        const double dx = p.x - pivot.x, dy = p.y - pivot.y;
        p = {pivot.x + c * dx - s * dy + shift.x, pivot.y + s * dx + c * dy + shift.y, p.z + shift.z};
    };
    for (int i = 0; i < size_; ++i) move(place_[i].pos);
    move(last_);
}

void Flown::unlink(int i) {
    for (int k = 0; k < place_[i].links; ++k) {
        Place& other = place_[place_[i].link[k]];
        int16_t* end = std::remove(other.link, other.link + other.links, static_cast<int16_t>(i));
        other.links = static_cast<int>(end - other.link);
    }
    place_[i].links = 0;
}

void Flown::visit(Vec3 p, double spacing) {
    if (here_ >= 0 && norm(p - last_) > kJump) here_ = -1;
    last_ = p;
    spacing_ = spacing;
    int at = -1;
    double nearest = 1;
    for (int i = 0; i < size_; ++i) {
        const Vec3 d = p - place_[i].pos;
        const double far = (d.x * d.x + d.y * d.y) / sq(kSame * spacing) + sq(d.z / kSameLevel);
        if (far < nearest) nearest = far, at = i;
    }
    if (at < 0) {
        at = next_;
        next_ = (at + 1) % kPlaces;
        if (size_ < kPlaces) ++size_;
        else unlink(at);
        place_[at].pos = p;
        place_[at].links = 0;
        time_[at] = static_cast<float>(kFar);
        then_[at] = -1;
    }
    if (here_ >= 0 && here_ != at) {
        Place &a = place_[here_], &b = place_[at];
        if (std::find(a.link, a.link + a.links, at) == a.link + a.links && a.links < kLinks && b.links < kLinks) {
            a.link[a.links++] = static_cast<int16_t>(at);
            b.link[b.links++] = static_cast<int16_t>(here_);
        }
    }
    here_ = at;
}

double Flown::reach(Vec3 from, Vec3 u) const {
    constexpr int kBins = 32;                       // of 0.25 m along the way
    constexpr double kBin = 0.25;
    constexpr float kNone = -99;
    float along[kPlaces];
    for (int i = 0; i < size_; ++i) {
        const Vec3 d = place_[i].pos - from;
        const double a = dot(d, u);
        const Vec3 off = d - a * u;
        const bool beside = a > -2 && a < kBins * kBin + 2 && (off.x * off.x + off.y * off.y) / sq(kBeside) + sq(off.z / kBesideLevel) < 1;
        along[i] = beside ? static_cast<float>(a) : kNone;
    }
    uint32_t flown = 0;
    for (int i = 0; i < size_; ++i) {
        if (along[i] <= kNone) continue;
        for (int k = 0; k < place_[i].links; ++k) {
            const int j = place_[i].link[k];
            if (j < i || along[j] <= kNone || std::max(along[i], along[j]) < 0) continue;
            const int first = static_cast<int>(std::max(std::min(along[i], along[j]), 0.0f) / kBin), last = static_cast<int>(std::max(along[i], along[j]) / kBin);
            for (int b = first; b <= last && b < kBins; ++b) flown |= 1u << b;
        }
    }
    // The vehicle is mostly between two places: the way begins at the next one.
    int b = 0;
    while (b * kBin < spacing_ && !(flown >> b & 1)) ++b;
    int end = 0;
    for (; b < kBins && (flown >> b & 1); ++b) end = b;
    return end * kBin;
}

void Flown::relax(double speed) {
    // Up and down the order in which the places were found.  A way that is not finished is no wrong one, only a longer one.
    for (int pass = 0, idle = 0; pass < 24 && idle < 2; ++pass) {
        bool changed = false;
        for (int m = 0; m < size_; ++m) {
            const int i = pass & 1 ? size_ - 1 - m : m;
            for (int k = 0; k < place_[i].links; ++k) {
                const int j = place_[i].link[k];
                const float t = time_[j] + static_cast<float>(norm(place_[i].pos - place_[j].pos) / speed);
                if (t < time_[i] - 1e-3f) time_[i] = t, then_[i] = static_cast<int16_t>(j), changed = true;
            }
        }
        idle = changed ? 0 : idle + 1;
    }
}

int Flown::route(Vec3* out, int most) const {
    int n = 0;
    Vec3 before = last_;
    for (int i = here_, left = kPlaces; i >= 0 && left > 0 && n < most; i = then_[i], --left)
        if (then_[i] < 0 ? i != here_ : norm(place_[i].pos - before) >= 2 * spacing_) out[n++] = before = place_[i].pos;
    return n;
}

bool Space::clear(Vec2 a, Vec2 b, double z, double spare, bool strict, bool around_person) const {
    bool ok = true;
    const auto check = [&](Vec2 p, double r) {
        if (ok) ok = distance_to_segment(p, a, b) >= (strict ? r : std::min(r, norm(p - a) - 0.05));
    };
    each([&](const Obstacle& o) {
        if (std::fabs(o.pos.z - z) < radius + o.radius + std::max(spare, 0.0)) check(xy(o.pos), radius + o.radius + spare);
    });
    if (around_person && keep_out > 0) check(xy(feet), keep_out + std::min(spare, 0.0));
    return ok;
}

double Space::in_view(Vec2 u, double far, double z) const {
    const Vec2 side{-u.y, u.x};
    double lines[3] = {kFar, kFar, kFar}, fits = far;  // free length of three parallel lines 1 m apart
    each([&](const Obstacle& o) {
        if (std::fabs(o.pos.z - z) >= radius + o.radius) return;
        const Vec2 to = xy(o.pos) - xy(feet);
        const double along = dot(to, u), off = dot(to, side), r = radius + o.radius + kPlanSpare;
        if (along < 0.7 || along - r > far) return;
        for (int k = 0; k < 3; ++k)
            if (std::fabs(off - (k - 1)) < 0.5) lines[k] = std::min(lines[k], along);
        if (std::fabs(off) < r) fits = std::min(fits, along - std::sqrt(r * r - off * off));
    });
    return std::max({lines[0], lines[1], lines[2]}) < far + 2 * radius ? fits : far;
}

// ----------------------------------------------------------------------------------------------- the way

int Navigator::node(Vec2 p) const {
    const double x = std::floor((p.x - origin_.x) / step_ + 0.5) + kGrid / 2, y = std::floor((p.y - origin_.y) / step_ + 0.5) + kGrid / 2;
    return x >= 0 && x < kGrid && y >= 0 && y < kGrid ? static_cast<int>(y) * kGrid + static_cast<int>(x) : -1;
}

bool Navigator::visible(Vec2 a, Vec2 b) const {
    const int n = static_cast<int>(std::ceil(norm(b - a) / (0.5 * step_)));
    for (int k = 1; k <= n; ++k) {
        const int i = node(a + (static_cast<double>(k) / n) * (b - a));
        if (i >= 0 && gap_[i] < 0) return false;
    }
    return true;
}

// Shortest ways to the goal from every node in a window around the vehicle.  Unknown space counts as free.
void Navigator::plan(Vec2 from, Vec2 goal, double z, double spare_z, double spare, bool around_person, bool any_end, const Space& space) {
    origin_ = from;
    step_ = std::max(kCellSize, space.radius / kNodesPerRadius);
    std::fill(gap_, gap_ + kNodes, 2.0f);
    std::fill(way_, way_ + kNodes, static_cast<float>(kFar));
    const auto block = [&](Vec2 p, double r) {
        r = std::min(r, norm(p - from) - 0.05);  // what is too close already only has to get no closer
        const Vec2 c = (1 / step_) * (p - from) + Vec2{kGrid / 2, kGrid / 2};
        const double wide = (r + 1.0) / step_;
        const int x0 = static_cast<int>(std::ceil(clamp(c.x - wide, 0, kGrid))), x1 = static_cast<int>(std::floor(clamp(c.x + wide, -1, kGrid - 1)));
        const int y0 = static_cast<int>(std::ceil(clamp(c.y - wide, 0, kGrid))), y1 = static_cast<int>(std::floor(clamp(c.y + wide, -1, kGrid - 1)));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                float& g = gap_[y * kGrid + x];
                g = std::min(g, static_cast<float>(step_ * std::hypot(x - c.x, y - c.y) - r));
            }
    };
    space.each([&](const Obstacle& o) {
        if (std::fabs(o.pos.z - z) < space.radius + o.radius + spare_z) block(xy(o.pos), space.radius + o.radius + spare);
    });
    if (space.keep_out > 0 && around_person) block(xy(space.feet), space.keep_out);
    constexpr int kCentre = kNodes / 2 + kGrid / 2;
    for (int i = 0; i < kNodes; ++i)
        if (i != kCentre && norm(place(i)) > space.fence) gap_[i] = -1;

    // Start values: the nodes around the goal, or the edge of the window when the goal is outside.  When the goal is too
    // close to something, all sides of that count: the near side of a wall is better than a long way to its far side.
    const bool inside = node(goal) >= 0;
    goal_gap_ = inside ? kFar : 0;
    for (int i = 0; inside && i < kNodes; ++i)
        if (gap_[i] >= 0) goal_gap_ = std::min(goal_gap_, norm(place(i) - goal));
    goal_taken_ = inside && goal_gap_ > 0.75 * step_;
    if (goal_gap_ > (any_end ? 0.1 * kFar : space.radius + 2.0)) return;
    for (int i = 0; i < kNodes; ++i) {
        const int x = i % kGrid, y = i / kGrid;
        const double d = norm(place(i) - goal);
        if (gap_[i] >= 0 && (inside ? d <= goal_gap_ + (goal_taken_ ? 2 * space.radius + 1 : step_) : x == 0 || y == 0 || x == kGrid - 1 || y == kGrid - 1))
            way_[i] = static_cast<float>(goal_taken_ ? 3 * d : d);
    }

    // Relax in the four sweep directions until nothing changes.
    const float half = 0.5f * static_cast<float>(step_);
    const auto weight = [&](int i) { return 1.0f + static_cast<float>(kTightCost) * std::max(0.0f, 1.0f - gap_[i]); };
    for (int pass = 0, idle = 0; pass < 100 && idle < 4; ++pass) {
        bool changed = false;
        for (int m = 0; m < kNodes; ++m) {
            const int y = pass & 2 ? kGrid - 1 - m / kGrid : m / kGrid, x = pass & 1 ? kGrid - 1 - m % kGrid : m % kGrid, i = y * kGrid + x;
            if (gap_[i] < 0) continue;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    if (x + dx < 0 || x + dx >= kGrid || y + dy < 0 || y + dy >= kGrid) continue;
                    const int j = i + dy * kGrid + dx;
                    if (way_[j] >= way_[i] || (dx && dy && (gap_[i + dx] < 0 || gap_[i + dy * kGrid] < 0))) continue;
                    const float d = way_[j] + (dx && dy ? 1.4142f : 1.0f) * half * (weight(i) + weight(j));
                    if (d < way_[i] - 1e-4f) { way_[i] = d; changed = true; }
                }
        }
        idle = changed ? 0 : idle + 1;
    }
}

// Goes down the plan from node `at` to the farthest node that `pos` can reach in a straight line; `all`: that is its end.
int Navigator::descend(Vec2 pos, int at, bool& all) const {
    all = false;
    for (int k = 0; k < 150; ++k) {
        int best = at;
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int x = at % kGrid + dx, y = at / kGrid + dy, j = y * kGrid + x;
                if (x < 0 || x >= kGrid || y < 0 || y >= kGrid || way_[j] >= way_[best]) continue;
                if (dx && dy && (gap_[at + dx] < 0 || gap_[at + dy * kGrid] < 0)) continue;
                best = j;
            }
        all = best == at;
        if (all || (norm(place(at) - pos) > 0.6 * step_ && !visible(pos, place(best)))) break;
        at = best;
    }
    return at;
}

// The next leg of the plan, seen from `pos`.  `there`: this is as good as it gets.
bool Navigator::look_ahead(Vec2 pos, Route& r, bool& there) const {
    int at = node(pos);
    if (at < 0) return false;
    if (way_[at] >= kNoWay) {  // pushed to where it is too close to something: take the best node around
        double least = kFar;
        for (int i = 0; i < kNodes; ++i) {
            const double far = norm(place(i) - pos);
            if (way_[i] < kNoWay && far < 3 * step_ && way_[i] + far < least) { least = way_[i] + far; at = i; }
        }
        if (least >= kFar) return false;
    }
    r.length = way_[at] + norm(place(at) - pos);
    bool all, rest;
    const int next = descend(pos, at, all);
    r.next = place(next);
    r.bend = 1;
    there = all && norm(r.next - pos) < 0.75 * step_;
    if (!all) {
        const Vec2 in = r.next - pos, out = place(descend(r.next, next, rest)) - r.next;
        const double n = norm(in) * norm(out);
        if (n > 1e-6) r.bend = std::sqrt(clamp(0.5 * (1 - dot(in, out) / n), 0, 1));
    }
    return true;
}

Route Navigator::find(double t, const dr_vehicle_state& veh, Vec3 goal, Vec2 via, const Space& space, double moved, double near_enough, bool point,
                      bool pinned, double stuck_time) {
    // Of a goal outside the fence the nearest place inside will do.
    const auto inside = [&](Vec2 p) { return std::min(1.0, std::max(space.fence - kCellSize, 0.0) / std::max(norm(p), 1e-3)) * p; };
    const Vec2 pos = xy(veh.pos), end = inside(xy(goal));
    const bool beyond = norm(end - xy(goal)) > 0;
    via = inside(via);
    const double straight = norm(end - pos);
    const auto restart = [&] { travelled_ = 0; best_ = length_ = kFar; best_t_ = t; planned_ = -kFar; };
    const auto open_way = [&] { restart(); blocked_ = announced_ = false; retry_ = kRetry; };
    if (fresh_) {
        fresh_ = over_ = false;
        doubt_ = -kFar;
        for (double& o : other_) o = -kFar;
        open_way();
    }
    travelled_ += moved;
    if (over_) level_ = std::max(level_, space.top);  // what is allowed changes with the estimate of the ground, and with the owner's word
    above_ = over_ || (above_ && veh.pos.z < goal.z - 0.5);

    Route r{};
    r.next = pos;
    r.length = straight;
    r.over = over_;
    r.level = over_ ? level_ : veh.pos.z;
    if (over_ && veh.pos.z > level_ + 0.3) {
        best_t_ = t;
        r.climbing = true;
        return r;
    }
    const double level = r.level, spare_z = over_ ? kOverSpare : 0.0;
    if (pinned) doubt_ = t + 3.0;
    if (t >= doubt_ && space.clear(pos, via, level, over_ ? spare_z : -kDirectSlack, false, point)) {
        // Come down again on the other side.  Right above a station that is too close to something it may come down too,
        // as far as the safety filter lets it.
        if (over_ && straight < climbed_ - space.radius && ((!point && straight < 0.5) || space.clear(pos, end, goal.z, 0.0, true, false))) over_ = false;
        open_way();
        r.next = end;
        r.direct = true;
        r.over = over_;
        return r;
    }
    if (blocked_ && t - blocked_t_ < retry_) {
        r.blocked = true;
        r.low = low_;
        return r;
    }
    if (blocked_) {
        blocked_ = false;
        retry_ = std::min(2 * retry_, 60.0);
        restart();
    }

    const Route hold = r;
    bool there = false;
    const auto look = [&](double spare, bool around_person) {
        planned_ = t;
        plan(pos, end, level, spare_z, spare, around_person, point || beyond, space);
        return look_ahead(pos, r, there);
    };
    bool found = t - planned_ < kReplan && look_ahead(pos, r, there);
    if (!found || (t - planned_ > 0.1 && !space.clear(pos, r.next, level, -kDirectSlack, false, true)))
        found = look(kPlanSpare, true) || look(-kDirectSlack, true);  // tight gaps only when there is no better way
    if (!found) r = hold;
    r.goal_taken = goal_taken_;
    if (found) {
        // The way found before turned out to be closed.  Another one gets its own chance.
        const bool other = r.length > length_ + kOtherWay && t - other_[others_] > kOtherTime;
        if (other) other_[others_] = t, others_ = (others_ + 1) % 3;
        if (other || r.length - travelled_ < best_ - kProgress) best_ = r.length - travelled_, best_t_ = t;
    }
    length_ = found ? r.length : kFar;
    const bool patient = found && t - best_t_ <= stuck_time;
    const auto stay = [&] {
        r.nearest = true;
        r.next = pos;
        return r;
    };
    // Near enough to a goal that is taken, that the vehicle does not get to because the limits leave no room there, or that
    // is behind something.  As near as it gets to a way-point that is taken: the next one may be free.
    if (found && ((goal_taken_ ? straight : r.length) < near_enough || (point && there)) && ((goal_taken_ && there) || !patient)) {
        if (there) best_t_ = t;
        return stay();
    }
    if (straight < near_enough && (found ? !goal_taken_ && r.length > 3 * near_enough : point)) return stay();
    if (patient && !over_) return r;

    // Climbing does not help when it is the subject who leaves no room to pass.
    if (space.keep_out > 0 && !point && !over_) {
        const Route round = r;
        const double length = length_;
        const bool shorter = look(kPlanSpare, false) && r.length < length - kOtherWay;
        planned_ = -kFar;
        r = round;
        if (shorter) {
            best_t_ = t;
            return stay();
        }
    }

    // No way round, or only one that gets longer and longer: try to go over it.
    low_ = level - kStep < space.top;
    bool open = !low_;
    space.each([&](const Obstacle& o) {
        const double above = level - o.pos.z;
        if (above > 0.5 && above < kStep + space.radius && norm(xy(o.pos) - pos) < 0.6 * space.radius + o.radius) open = false;
    });
    if (open) {
        if (!over_) climbed_ = straight;
        restart();
        over_ = r.over = r.climbing = true;
        r.level = level_ = level - kStep;
    } else if (!patient) {  // else: as high as it may go, once more round it
        blocked_ = r.blocked = true;
        r.low = low_;
        blocked_t_ = t;
        r.news = !announced_;
        announced_ = true;
    }
    if (r.climbing || r.blocked) r.next = pos;
    return r;
}

}  // namespace dragon
