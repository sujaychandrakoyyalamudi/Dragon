// What is known of the surroundings, obstacles and places where the vehicle has been, and the way round obstacles.
#pragma once

#include "math.hpp"

namespace dragon {

constexpr int kMaxCells = 2048;
constexpr double kCellSize = 0.5;        // m
constexpr double kFar = 1e9;

struct Obstacle {
    Vec3 pos;              // the point of the newest scan in this cell that is nearest to the vehicle
    double radius;
    double first, seen;    // times of the first and the newest scan
    double looked;         // time of the newest scan that looked through this place
    double gap;            // m from the vehicle at the newest scan
    int trust;             // grows with every scan that sees it, shrinks with every one that looks through it
    int32_t key[3];
    int16_t next;          // in the hash chain
    int16_t newer, older;  // in the order of the newest scans
};

// The places where the vehicle has been in this flight and how it got from one to the next.  Nothing stood there then: it may
// go there again without seeing the way.  When the memory is full the oldest places are forgotten.
class Flown {
public:
    static constexpr int kPlaces = 2048;
    void clear() { size_ = next_ = 0; here_ = -1; }
    void rebase(Vec3 pivot, Vec3 shift, double turn);
    void visit(Vec3 p, double spacing, bool returning);  // the vehicle is at p now
    double reach(Vec3 from, Vec3 u) const;        // m that it can fly from there in the direction u (unit vector) beside such places
    // Seconds from here to the goal along these places at `speed`; straight(p) are the seconds straight on from a place p.  On its
    // way back the vehicle goes straight on from places that it knew before: one that it has found since may be a dead end.  But it may
    // go down again where it has climbed.
    template <class F>
    double plan(const F& straight, double speed) {
        if (here_ < 0) return kFar;
        for (int i = 0; i < size_; ++i) {
            const bool closed = place_[i].tried && std::hypot(place_[i].pos.x - last_.x, place_[i].pos.y - last_.y) > kAbove;
            time_[i] = static_cast<float>(closed ? kFar : straight(place_[i].pos));
            then_[i] = -1;
        }
        relax(speed);
        return time_[here_];
    }
    int route(Vec3* out, int most) const;         // the way that this takes, up to where it goes straight on; returns the number of points

private:
    static constexpr int kLinks = 8;
    static constexpr double kAbove = 1.0;         // m to the side: still the same place, only higher or lower
    struct Place { Vec3 pos; int16_t link[kLinks]; int links; bool tried; };  // tried: found on this way back
    void relax(double speed);
    void unlink(int i);

    Place place_[kPlaces];
    float time_[kPlaces];
    int16_t then_[kPlaces];
    int size_ = 0, next_ = 0, here_ = -1;
    Vec3 last_{};                                 // where the vehicle was at the last visit
    double spacing_ = 0.5;
    bool returning_ = false;
};

// Bounded set of the points that the sensors saw lately, one for each 0.5 m cell.
class ObstacleMap {
public:
    ObstacleMap() { clear(); }
    void clear();
    void add(Vec3 p, double radius, double t, Vec3 vehicle);
    void confirm(Vec3 p, double t);        // something is there: what is remembered next to it is not forgotten yet
    // Something was seen at `hit` from `eye`, so nothing is in the way there: what is remembered well in front of it is
    // forgotten when that happens again and again.  It has moved, or the autopilot's position has drifted.
    void look_through(Vec3 eye, Vec3 hit, double radius, double t);
    void forget(double t, double memory, double brief = 3.0);   // s, `brief` for what was in view for less than a second: somebody walking by
    void rebase(Vec3 pivot, Vec3 shift, double turn);
    int size() const { return size_; }

    void heard(int source, double t) { heard_[source] = std::max(heard_[source], t); }
    bool alive(int source, double t) const { return t - heard_[source] < 0.5; }

    Flown flown;

    template <class F>
    void each(F&& f) const {               // newest first
        for (int i = newest_; i >= 0; i = cell_[i].older) f(cell_[i]);
    }

private:
    static int bucket(const int32_t* key);
    int at(const int32_t* key) const;      // -1: nothing remembered there
    void link(int i);
    void unlink(int i);
    void drop(int i);

    Obstacle cell_[kMaxCells];
    int16_t head_[kMaxCells];
    int16_t free_, newest_, oldest_;       // free cells are chained by `next`
    int size_;
    double heard_[DR_OBS_SOURCES];
};

// Tells points on the ground from obstacles.
class Ground {
public:
    // What is as high as the vehicle is no ground, however low that may be.
    Ground(const dr_vehicle_state& veh, bool person, Vec3 feet, double thickness) : veh_(veh), thickness_(std::min(thickness, veh.agl)) {
        // The person stands on the ground too: with both places the slope between them is known.
        const Vec2 to{feet.x - veh.pos.x, feet.y - veh.pos.y};
        far_ = norm(to);
        if (person && far_ > 2.0) {
            to_ = (1 / far_) * to;
            slope_ = clamp((feet.z - veh.pos.z - veh.agl) / far_, -1, 1);
        }
    }
    bool is_ground(Vec3 p) const {
        const Vec2 q{p.x - veh_.pos.x, p.y - veh_.pos.y};
        if (!std::isfinite(veh_.agl)) return p.z - veh_.pos.z > std::tan(deg(25)) * norm(q);
        return p.z > veh_.pos.z + veh_.agl + slope_ * clamp(dot(q, to_), -far_, 1.5 * far_) - thickness_;
    }

private:
    dr_vehicle_state veh_;
    double thickness_, far_ = 0, slope_ = 0;
    Vec2 to_{};
};

// The surroundings in this step.  The vehicle keeps a cylinder around itself free: `radius` to all sides, up and down.
struct Space {
    const ObstacleMap& map;
    double radius;         // vehicle radius + margin
    bool person;           // the subject is tracked, so points on them are not obstacles
    Vec3 feet;
    double tall;
    double keep_out;       // radius around the place where the subject is or should be; 0 when that is not known
    double fence;          // largest distance from home
    double top;            // NED z of the highest level allowed
    double blur = 0;       // m by which the subject may stand beside `feet`

    // What is taken for an obstacle there would stand in the way of a vehicle that follows them.
    bool on_person(Vec3 p, double r) const {
        return person && std::hypot(p.x - feet.x, p.y - feet.y) < 0.7 + r + std::min(blur, 1.0) && p.z < feet.z + 0.5 && p.z > feet.z - tall - 0.7;
    }
    template <class F>
    void each(F&& f) const {
        map.each([&](const Obstacle& o) { if (!on_person(o.pos, o.radius)) f(o); });
    }
    // Is the straight way from a to b free at height z, with `spare` m more (or less) than the usual clearance?
    // Obstacles that are too close already only have to get no closer, unless `strict`.
    bool clear(Vec2 a, Vec2 b, double z, double spare, bool strict, bool around_person) const;
    // Largest distance from the subject in the direction u, up to `far`, at which the vehicle still sees them past the
    // walls and buildings that are remembered at height z.  Trunks and poles do not count: they hide nobody for long.
    double in_view(Vec2 u, double far, double z) const;
};

struct Route {
    bool direct;           // nothing is in the way
    bool blocked;          // no way found: hold
    bool low;              // ... and none was tried farther up, because the vehicle must not go there
    bool news;             // ... for the first time
    bool climbing;         // rise to `level` first
    bool over;             // stay at `level`
    bool goal_taken;       // the goal itself is too close to an obstacle
    bool nearest;          // the vehicle is as close to the goal as it can be
    bool blind;            // no sensor looks far enough that way: hold
    double aside;          // rad, from there to where the limits let the vehicle go
    double level;          // NED z
    Vec2 next;             // fly straight to this point
    double bend;           // sine of half the angle by which the way turns there
    double length;         // m along the way to the goal
};

// Finds the way to a goal: straight, round what is remembered, or over it.
class Navigator {
public:
    void reset() { fresh_ = true; }        // another goal
    void replan() { planned_ = kNever; }     // another goal, on the way round the same things
    void wait(double dt) { best_t_ += dt; }  // the vehicle had to hold: that does not mean that this way is no good
    bool above() const { return above_; }    // it has flown over something and is not down again
    // `via` is a point on the way that the vehicle would take without obstacles.  `pinned`: something stops it there.
    // `moved` is how far the subject has taken the goal along since the last step.  When something is too close to the goal, or
    // between it and the vehicle, a place `near_enough` m from it will do.  `point`: the goal is a way-point, not a station.
    Route find(double t, const dr_vehicle_state& veh, Vec3 goal, Vec2 via, const Space& space, double moved, double near_enough, bool point,
               bool pinned, double stuck_time);

private:
    static constexpr int kGrid = 48, kNodes = kGrid * kGrid;
    void plan(Vec2 from, Vec2 goal, double z, double spare_z, double spare, bool around_person, bool any_end, const Space& space);
    int node(Vec2 p) const;
    Vec2 place(int i) const { return {origin_.x + (i % kGrid - kGrid / 2) * step_, origin_.y + (i / kGrid - kGrid / 2) * step_}; }
    bool visible(Vec2 a, Vec2 b) const;
    int descend(Vec2 pos, int at, bool& all) const;
    bool look_ahead(Vec2 pos, Route& r, bool& there) const;

    bool fresh_ = true;
    double travelled_ = 0;              // m by the goal
    double best_ = kFar, best_t_ = kNever;  // shortest way so far
    double length_ = kFar;              // m, the way in the last step
    double other_[3]{};                 // times when the way turned out to be closed and another one was taken
    int others_ = 0;
    double planned_ = kNever;           // time of the plan
    bool over_ = false, above_ = false, blocked_ = false, low_ = false, announced_ = false;
    double level_ = 0;                  // height to fly over something
    double climbed_ = 0;                // m to the goal where it began to rise
    double blocked_t_ = kNever, retry_ = 0;  // s until another attempt after no way was found
    double doubt_ = kNever;             // until then the straight way is not trusted

    Vec2 origin_{};                     // the vehicle's place when it was planned; centre of the grid
    double step_ = kCellSize;           // m between two nodes; more for a large vehicle, whose window has to be larger too
    float gap_[kNodes]{};               // m to spare at each node; negative = too close
    float way_[kNodes]{};               // length of the way from there to the goal, longer where it is tight
    bool goal_taken_ = false;
    double goal_gap_ = 0;               // m from the goal to the nearest free node
};

}  // namespace dragon
