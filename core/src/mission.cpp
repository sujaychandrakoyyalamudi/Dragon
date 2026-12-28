#include "mission.hpp"

#include <limits>

namespace dragon {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kShotExact = 0.5;        // of the distance: how far off its station a shot is still good enough to stay on this side of a wall
constexpr double kBrakeShare = 0.6;       // of max_accel for slowing down on a path
constexpr double kReached = 0.6;          // m
constexpr double kPassed = 1.5;           // m beside a way-point that is not the last one
constexpr double kLineClimb = 1.5;        // 1/s, height off the line -> climb rate
constexpr double kTrailExact = 3.5;       // m on top of the clearance: the trail is only as good as the estimates were, far away
constexpr double kGiveUp = 3.0;           // s without getting closer to a way-point nearby that limits keep out of reach
constexpr double kGiveUpStuck = 8.0;      // s without any way to a way-point, a second attempt included
constexpr double kBesideThem = 1.5;       // of min_distance: a way-point that near is as good as reached when somebody stands beside it
constexpr double kGlide = 1.0;            // steepest way down at the end of the way back
constexpr double kTrailSpare = 0.5;       // of min_distance, between the drone and the head of a person who is still there
constexpr double kTrailLook = deg(-10);
constexpr double kFarSearch = 3.0, kNearSearch = 0.5;  // times return_distance: where the middle of the picture is on the two turns of the
                                                       // search.  One picture (44 deg high) begins where the other ends
constexpr double kLastStretch = 1.0;      // m/s, for the last return_distance of the trail
constexpr double kLookAhead = 1.5;        // s of holding without sight until the camera looks where a planned path leads
constexpr double kBlindPlan = 15.0;       // s of holding without sight until a plan ends in the way back
constexpr double kBlindReturn = 10.0;     // ... and until the way back is given up
constexpr double kSilent = 3.0;           // s without the scanner until a plan ends in the way back
constexpr double kUnseen = 0.3;           // m/s, reckoned for a way that nothing sees: it may open when the wind drops
constexpr double kOwnPays = 0.9;          // of the time that the direct way takes: then the vehicle goes back along its own way
constexpr double kOwnGain = 2.0;          // s that it has to save, and by which every new start on it has to be nearer than the last one: that ends
constexpr double kOwnExact = 0.5;         // m
constexpr double kOwnWidth = 1.5;         // m beside its own way that wind may have pushed the vehicle to; from farther away it creeps back ...
constexpr double kCreep = 0.5;            // ... with this, m/s
constexpr double kOwnClosed = 30.0;       // s until its own way is tried again from its end or after something stood in it, or the direct one after it was held there
constexpr double kArrived = 0.5;          // m, and the same in m/s for the averaged velocity ...
constexpr double kArrivedTime = 1.0;      // ... for this many seconds
constexpr double kNearBlind = 3.0;        // s of holding without sight, or beside other people, not far from the person: that is near enough ...
constexpr double kNearHeight = 1.0;       // ... when it is not higher than so many m above the end of the way back
constexpr double kLeanHigh = 0.85, kLeanLow = 0.6;
constexpr double kMost = 1e4, kMostAside = 1.5;    // m, rad, m/s or s in a plan; tangent units from the middle of the picture

Vec2 xy(Vec3 v) { return {v.x, v.y}; }

bool finite(const Vec3& v, double limit) { return sane(v.x, limit) && sane(v.y, limit) && sane(v.z, limit); }

bool nearby(Vec3 p, const PlanInput& in) { return norm(xy(p) - xy(in.veh.pos)) < 3.0; }

// A way-point beyond the limits is replaced by the nearest place inside.
Vec3 limited(Vec3 p, const PlanInput& in, const dr_limits& lim) {
    p.z = std::max(p.z, 0.3 - lim.max_alt_above_home);
    const double r = std::hypot(p.x, p.y), fence = std::max(lim.max_radius_from_home - 1.0, 0.5 * lim.max_radius_from_home);
    if (r > fence) p.x *= fence / r, p.y *= fence / r;
    if (in.tracked()) {
        const Vec2 rel = xy(p) - xy(in.pos), here = xy(in.veh.pos) - xy(in.pos);
        const double d = norm(rel), keep = 1.15 * lim.min_distance;
        const Vec2 out = d > 0.3 ? (1 / d) * rel : (1 / std::max(norm(here), 0.1)) * here;
        if (d < keep) p.x = in.pos.x + keep * out.x, p.y = in.pos.y + keep * out.y;
    }
    if (std::isfinite(in.below()) && nearby(p, in))
        p.z = std::min(p.z, std::max(in.veh.pos.z + in.below() - lim.min_agl - 0.1, in.top(lim) - Planner::kLift * lim.min_agl));
    return p;
}

// m/s with which the vehicle goes down where it has arrived.
double sink_speed(const dr_config& cfg) { return std::min(cfg.careful ? Planner::kSink : kFar, cfg.limits.max_speed_down); }

}  // namespace

void Mission::set_mode(int mode) {
    if (mode < DR_MODE_SHOT || mode > DR_MODE_HOLD) return;
    if (mode == DR_MODE_PLAN && item_ < 0) mode = DR_MODE_HOLD;
    if (mode == mode_ && !(mode == DR_MODE_RETURN && (phase_ == DR_RET_ARRIVED || phase_ == DR_RET_FAILED))) return;
    mode_ = mode;
    fresh_ = true;
    set_phase(DR_RET_IDLE);
}

int Mission::set_plan(const dr_plan_item* items, int n, const Vec3* points, int m) {
    if (!items || n < 1 || n > DR_PLAN_MAX_ITEMS) return -1;
    if (m < 0 || m > DR_PLAN_MAX_POINTS || (m > 0 && !points)) return -2;
    for (int i = 0; i < m; ++i)
        if (!finite(points[i], kMost)) return -3;
    for (int i = 0; i < n; ++i) {
        const dr_plan_item& it = items[i];
        if (it.kind < DR_ITEM_SHOT || it.kind > DR_ITEM_RETURN) return -4;
        if ((it.kind == DR_ITEM_SHOT || it.kind == DR_ITEM_WAIT) && !(it.duration >= 0 && it.duration < 1e5)) return -5;
        if (it.kind == DR_ITEM_SHOT) {
            const dr_shot& s = it.shot;  // NaN means "keep" in the first three
            for (double v : {s.distance, s.height, s.azimuth})
                if (!std::isnan(v) && !sane(v, kMost)) return -6;
            for (double v : {s.distance_rate, s.height_rate, s.azimuth_rate, s.duration})
                if (!sane(v, kMost)) return -6;
            if (!sane(s.frame_x, kMostAside) || !sane(s.frame_y, kMostAside) || s.azimuth_ref < DR_AZ_WORLD || s.azimuth_ref > DR_AZ_FREE) return -6;
        }
        if (it.kind != DR_ITEM_PATH) continue;
        if (it.path_first < 0 || it.path_count < 1 || it.path_count > m || it.path_first > m - it.path_count) return -7;
        if (it.path_frame != DR_PATH_WORLD && it.path_frame != DR_PATH_SUBJECT) return -8;
        if (!(it.speed > 0 && it.speed < 1e3)) return -9;
        if (it.aim < DR_AIM_SUBJECT || it.aim > DR_AIM_AHEAD || (it.aim == DR_AIM_POINT && !finite(it.aim_point, kMost))) return -10;
    }
    std::copy(items, items + n, items_);
    std::copy(points, points + m, points_);
    count_ = n;
    item_ = -1;
    if (mode_ == DR_MODE_PLAN) set_mode(DR_MODE_HOLD);
    return 0;
}

void Mission::plan_start(double t) {
    if (count_ == 0) return set_mode(DR_MODE_HOLD);
    mode_ = DR_MODE_PLAN;
    item_ = 0;
    start_ = t;
    begun_ = go_on_ = false;
    hover_ = true;
    fresh_ = true;
    set_phase(DR_RET_IDLE);
}

void Mission::new_subject() {
    for (Station* s : {&shot_, &item_shot_, &back_}) s->restart();
    trail_n_ = trail_from_ = 0;
    home_valid_ = false;
    if (phase_ != DR_RET_IDLE) set_phase(DR_RET_IDLE);
    fresh_ = true;
}

void Mission::new_clock() {
    new_subject();
    if (mode_ == DR_MODE_PLAN || mode_ == DR_MODE_RETURN) set_mode(DR_MODE_HOLD);
    item_ = -1;
    shot_.since = kNever;
    share_ = 1;
    leaning_ = 0;
    own_closed_ = held_ = weighed_ = kNever;
    own_least_ = kFar;
}

void Mission::rebase(Vec3 pivot, Vec3 shift, double turn) {
    const double c = std::cos(turn), s = std::sin(turn);
    const auto move = [&](Vec3& p) {
        const double dx = p.x - pivot.x, dy = p.y - pivot.y;
        p = {pivot.x + c * dx - s * dy + shift.x, pivot.y + s * dx + c * dy + shift.y, p.z + shift.z};
    };
    for (Vec3& p : trail_) move(p);
    for (Vec3* p : {&last_, &home_, &own_for_, &path_.start, &path_.from, &way_.start, &way_.from}) move(*p);
    if (item_ >= 0 && items_[item_].kind == DR_ITEM_PATH && items_[item_].path_frame == DR_PATH_SUBJECT) move(origin_);
}

void Mission::set_phase(int phase) {
    // A person who comes in and out of view behind something does not make it a new way home.
    if (direct_ || std::min(phase, phase_) < DR_RET_DIRECT || std::max(phase, phase_) > DR_RET_TRAIL) fresh_ = true;
    phase_ = phase;
    phase_t_ = settled_ = blind_t_ = 0;
    given_up_ = nearest_ = false;   // as near as it got to the place before is not as near as it gets to the next one
    replan_ = true;                 // and the end of the way there is not the end of the way here
    ahead_ = -1;
    if (phase != DR_RET_TRAIL) own_ = false;
}

void Mission::stop_plan(int mode) {
    mode_ = mode;
    fresh_ = true;
    set_phase(DR_RET_IDLE);
}

// ------------------------------------------------------------------------------------------- way-points

// Flies along a line of way-points; false at its end.  Where something is in the way `exact` says how well it has to be followed.
template <class Point>
bool Mission::along(Line& line, int n, const Point& point, double exact, double speed, const PlanInput& in, const dr_config& cfg, double dt, Task& task) {
    const dr_limits& lim = cfg.limits;
    double around = std::max(kPassed, exact + cfg.vehicle_radius + cfg.obstacle_margin);
    const double wide = direct_ ? std::max(kPassed, exact) : around;
    if (kept_ > 0) around = std::max(around, kBesideThem * lim.min_distance);
    const Vec3 pos = in.veh.pos;
    const double now = norm(in.veh.vel), brake = kBrakeShare * lim.max_accel;
    const auto at = [&](int i) { return limited(point(i), in, lim); };

    if (!direct_ || kept_ > 0) line.from = pos;     // after a detour, and round somebody who stands there, straight on and not back to the old line
    Vec3 b{}, leg{};
    double len = 0, left = 0, gap = 0;  // m: length of this leg, still to go along it, straight to its end
    if (blocked_) line.stuck += dt;
    for (;; ++line.next, line.from = b, line.nearest = kFar, line.idle = line.stuck = 0, fresh_ = true, nearest_ = false) {
        if (line.next >= n) return false;
        b = at(line.next), leg = b - line.from;
        len = norm(leg), gap = norm(b - pos);
        left = len > 0.01 ? dot(b - pos, leg) / len : 0.0;
        if (gap < line.nearest - 0.2 || !direct_ || blind_) line.nearest = gap, line.idle = 0;
        else line.idle += dt;
        const bool last = line.next == n - 1, passed = left <= 0 && norm(b - pos - (left / std::max(len, 0.01)) * leg) < wide;
        const bool there = last ? gap < kReached && now < 0.5 : gap < kReached || passed;
        if (!there && !nearest_ && (line.idle < kGiveUp || gap > around) && line.stuck < kGiveUpStuck) break;
    }
    left = clamp(left, 0, len);

    // The place `far` m further on along the line.
    const auto ahead = [&](double far) {
        if (far < left) return b - ((left - far) / len) * leg;
        far -= left;
        Vec3 p = b;
        for (int i = line.next + 1; i < n; ++i) {
            const Vec3 q = at(i);
            const double l = norm(q - p);
            if (l > far) return p + (far / l) * (q - p);
            far -= l;
            p = q;
        }
        return p;
    };

    // Slow enough for the corners ahead and for the end.
    double v = std::min(speed, lim.max_speed_xy), far = left;
    Vec3 p = b, dir = (1 / std::max(len, 0.01)) * leg;
    for (int i = line.next; 2 * brake * far < sq(speed); ++i) {
        if (i == n - 1) {
            v = std::min(v, braking_speed(std::max(far, line.next == i ? gap : 0.0), cfg.pos_gain, brake));
            break;
        }
        const Vec3 q = at(i + 1);
        const double l = norm(q - p);
        if (l > 0.01) {
            const Vec3 then = (1 / l) * (q - p);
            const double bend = std::sqrt(std::max(0.5 * (1 - dot(dir, then)), 0.0));
            v = std::min(v, corner_speed(bend, far, brake));
            dir = then;
        }
        p = q;
        far += l;
    }

    const Vec3 to = ahead(0.4 + 0.8 * now) - pos;  // makes up for the time that the vehicle needs to respond
    task.move = Task::kPoint;
    task.velocity = (v / std::max(norm(to), 0.05)) * to;
    // From above the line, after flying over something, it goes on while it sinks.  It has to be down at the end, and where it could
    // not be down enough to pass.
    const double flat = norm(xy(to)), slow = v * flat / std::max(norm(to), 0.05);
    double on = v * norm(xy(leg)) / std::max(len, 0.01);
    if (line.next == n - 1 || b.z - pos.z > wide) on = std::min(on, braking_speed(norm(xy(b) - xy(pos)), cfg.pos_gain, brake));
    if (to.z > 0 && on > slow) {
        // Towards the line below it: the nearest place on a steep one lies beside the vehicle, and now ahead of it, now behind.
        const double run = norm(xy(leg)), rest = run > 0.5 ? dot(xy(b - pos), xy(leg)) / run : 0.0, reach = 0.4 + 0.8 * norm(xy(in.veh.vel));
        const Vec2 aim = xy(b) - xy(pos) - (rest > reach ? (rest - reach) / run : 0.0) * xy(leg);
        const double d = norm(aim);
        if (d > 0.05) task.velocity = {on / d * aim.x, on / d * aim.y, std::min(task.velocity.z, lim.max_speed_down)};
    }
    task.velocity.z = clamp(task.velocity.z, -kLineClimb * std::fabs(to.z), kLineClimb * std::fabs(to.z));     // also while it has to wait
    task.speed = speed;
    task.exact = exact;
    task.goal = b;
    task.via = xy(left > 10 ? b - ((left - 10) / len) * leg : b);
    const Vec2 along = xy(ahead(6.0)) - xy(pos);
    if (direct_ && norm(along) > 1.0) {
        look_az_ = std::atan2(along.y, along.x);
        // Not round the corner while the vehicle still needs the camera's depth to get there.
        if (cfg.careful && flat > 0.05) {
            const double way = std::atan2(to.y, to.x) + aside_;
            look_az_ = wrap(way + clamp(wrap(look_az_ - way), -Planner::kLookAside, Planner::kLookAside));
        }
    }
    return true;
}

// ------------------------------------------------------------------------------------------ flight plan

void Mission::begin_item(const PlanInput& in, double t) {
    const dr_plan_item& it = items_[item_];
    const bool around = it.kind == DR_ITEM_PATH && it.path_frame == DR_PATH_SUBJECT;
    if (around && in.status != DR_TRACK_TRACKING) return stop_plan(DR_MODE_RETURN);
    begun_ = fresh_ = true;
    go_on_ = false;
    clock_ = progress_ = 0;
    set_phase(DR_RET_IDLE);
    events_ |= DR_EVT_ITEM_CHANGED;
    if (it.kind == DR_ITEM_SHOT) {
        item_shot_.set(std::max(t, start_), it.shot);
        hover_ = it.shot.hold_position != 0;
    } else if (it.kind == DR_ITEM_WAIT) {
        dr_shot& s = item_shot_.shot;
        s.distance_rate = s.height_rate = s.azimuth_rate = 0;
    } else if (it.kind == DR_ITEM_PATH) {
        origin_ = around ? in.pos : Vec3{0, 0, 0};
        path_ = Line{};
        path_.start = path_.from = in.veh.pos;
        look_az_ = in.cam.az;
        hover_ = true;
    }
}

Task Mission::run_item(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    const dr_plan_item& it = items_[item_];
    Task task{};
    if (it.kind == DR_ITEM_RETURN) return come_back(in, map, cfg, t, dt);
    if (it.kind == DR_ITEM_PATH) {
        // Neither higher than allowed nor too low over the ground.  Where the rangefinder sees that, it may be lower farther on; but
        // where it is a guess, nothing would show that it is wrong.
        const double top = in.top(cfg.limits), floor = in.guessed_ground() - std::max(cfg.limits.min_height, cfg.limits.min_agl);
        const auto point = [&](int i) {
            Vec3 p = origin_ + points_[it.path_first + i];
            p.z = std::max(p.z, top);
            if (!std::isfinite(in.veh.agl) || nearby(p, in)) p.z = std::min(p.z, floor);
            return p;
        };
        if (it.aim == DR_AIM_POINT) {
            task.look = Task::kAt;
            task.at = it.aim_point;
        }
        task.keep_looking = true;
        if (in.flying() && !along(path_, it.path_count, point, 1.0, it.speed, in, cfg, dt, task)) go_on_ = true;
        task.floor = floor;
        if (!go_on_) {
            const double asked = origin_.z + points_[it.path_first + path_.next].z;
            cut_ = asked < top ? Planner::top_flags(cfg) : asked > point(path_.next).z ? DR_LIM_HEIGHT : 0;
        }
        // Where only the camera's depth could see the way, the camera looks there until the next way-point.
        if (blind_t_ > kLookAhead && map.alive(1, t)) ahead_ = path_.next;
        if (it.aim == DR_AIM_AHEAD || ahead_ == path_.next) {
            task.look = Task::kToward;
            task.az = look_az_;
        }
        double done = 0, all = 0;
        Vec3 last = path_.start;
        for (int i = 0; i < it.path_count; ++i) {
            const double leg = norm(point(i) - last);
            all += leg;
            if (i < path_.next) done += leg;
            else if (i == path_.next) done += clamp(leg - norm(point(i) - in.veh.pos), 0, leg);
            last = point(i);
        }
        progress_ = std::max(progress_, all > 0 ? clamp(done / all, 0, 1) : 0.0);
        if (go_on_) progress_ = 1;
        clock_ += dt;
        return task;
    }

    const bool shot = it.kind == DR_ITEM_SHOT;
    task.move = hover_ && !shot ? Task::kStay : Task::kStation;
    task.station = &item_shot_;
    task.exact = std::max(1.0, kShotExact * item_shot_.distance);
    if (!hover_ && (in.status == DR_TRACK_LOST || in.status == DR_TRACK_IDLE)) {
        stop_plan(DR_MODE_RETURN);
        return come_back(in, map, cfg, t, dt);
    }
    const double length = it.duration > 0 || !shot ? it.duration : it.shot.duration;
    if (t >= start_ && (hover_ || in.tracked())) clock_ += dt;
    progress_ = length > 0 ? clamp(clock_ / length, 0, 1) : 0.0;
    if (length > 0 ? clock_ >= length : !shot) go_on_ = true;  // a wait of 0 s is over at once
    return task;
}

// ------------------------------------------------------------------------------------------ coming back

Vec3 Mission::trail_point(int i, const dr_config& cfg) const {
    const int k = trail_from_ + i * kStride;
    const Vec3 p = k + kStride >= trail_n_ ? last_ : step_at(k);
    return p - Vec3{0, 0, clamp(cfg.subject_height + kTrailSpare * cfg.limits.min_distance, cfg.limits.min_height, cfg.limits.max_height)};
}

// Elevation of the middle of a person `far` m away who stands as high as the last known place.
double Mission::look_down(const PlanInput& in, double far) const { return -std::atan2(last_.z - 0.5 * in.body_height - in.veh.pos.z, far); }

Task Mission::come_back(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    const bool seen = in.tracked();
    Task task{};
    phase_t_ += dt;
    const auto give_up = [&] {
        set_phase(DR_RET_FAILED);
        given_up_ = true;
        events_ |= DR_EVT_RETURN_FAILED;
        return Task{};
    };

    // Along the way that the vehicle has flown itself, while that is faster.
    if (own_ && blocked_) own_closed_ = t;
    if (own_ && (blocked_ || !own_pays_)) set_phase(DR_RET_IDLE);
    if (!own_ && own_pays_ && in.flying() && phase_ != DR_RET_ARRIVED && phase_ != DR_RET_FAILED && t - own_closed_ > kOwnClosed) {
        own_n_ = map.flown.route(own_way_, kOwn);
        if (own_n_ > 0) {
            way_ = Line{};
            way_.start = way_.from = in.veh.pos;
            look_az_ = in.cam.az;
            set_phase(DR_RET_TRAIL);
            own_ = fresh_ = true;
            own_least_ = own_new_;
        }
    }
    if (own_) {
        const double speed = Planner::again(map, t);
        if (!in.flying() || along(way_, own_n_, [&](int i) { return own_way_[i]; }, kOwnExact, speed, in, cfg, dt, task)) {
            const Vec3 leg = task.goal - way_.from;
            const double len = norm(leg), at = len > 0.01 ? clamp(dot(in.veh.pos - way_.from, leg) / len, 0, len) : 0.0;
            const Vec3 off = in.veh.pos - way_.from - (len > 0.01 ? at / len : 0.0) * leg;
            task.known = norm(off) < kOwnWidth ? speed : kCreep;
            if (!seen) {
                task.look = Task::kToward;
                task.az = look_az_;
                task.el = kTrailLook;
            }
            return task;
        }
        task = Task{};
        own_pays_ = false;
        if (own_n_ < kOwn) own_closed_ = t;     // it has just come from there
        set_phase(DR_RET_IDLE);
    }

    if (seen && phase_ != DR_RET_DIRECT && phase_ != DR_RET_ARRIVED && !given_up_) {
        dr_shot s{};
        s.azimuth_ref = DR_AZ_FREE;
        s.distance = cfg.return_distance;
        s.height = cfg.return_height;
        back_.set(t, s);
        set_phase(DR_RET_DIRECT);
    }
    if (!seen && (phase_ == DR_RET_IDLE || phase_ == DR_RET_DIRECT || phase_ == DR_RET_ARRIVED)) {
        if (in.status == DR_TRACK_IDLE || trail_n_ == 0) {
            set_phase(DR_RET_FAILED);
            events_ |= DR_EVT_RETURN_FAILED;
        } else if (in.flying()) {  // start at the place on the trail that is nearest, the later one of two
            double best = kFar;
            for (int i = oldest_step(); i < trail_n_; ++i) {
                const double d = norm(xy(step_at(i)) - xy(in.veh.pos));
                if (d < best + 1.0) trail_from_ = i;
                best = std::min(best, d);
            }
            way_ = Line{};
            way_.start = way_.from = in.veh.pos;
            look_az_ = in.cam.az;
            set_phase(DR_RET_TRAIL);
        }
    }

    if (phase_ == DR_RET_DIRECT || phase_ == DR_RET_ARRIVED) {
        if (blind_t_ > kBlindReturn && phase_ == DR_RET_DIRECT) return give_up();
        // Stay as high as it is until the end is near: that is where the person can be seen and obstacles are few.  From high up the
        // camera looks down too steeply to see the way with its depth: lower.
        const double left = std::fabs(norm(xy(in.veh.pos) - xy(in.pos)) - cfg.return_distance), h = in.feet() - in.veh.pos.z;
        const bool steep = blind_ && map.alive(1, t);
        back_.shot.height = back_.height = clamp(h, cfg.return_height, std::min(cfg.return_height + (steep ? 0.0 : kGlide * std::max(left - 1.0, 0.0)), cfg.limits.max_height));
        task.move = Task::kStation;
        task.station = &back_;
        task.lowest = cfg.return_height;
        task.speed = cfg.return_speed;
        // On the way round something the camera looks where the vehicle flies, if nothing else sees that.
        if (direct_) ahead_ = -1;
        else if (blind_t_ > kLookAhead && map.alive(1, t)) ahead_ = 0;
        if (ahead_ >= 0) {
            task.look = Task::kToward;
            task.az = look_az_;
            task.el = kTrailLook;
        }
    } else if (phase_ == DR_RET_TRAIL) {
        const auto point = [&](int i) { return trail_point(i, cfg); };
        // Whoever waits for the drone mostly stands near the end of the trail, and may not be recognised yet.
        const double far = norm(xy(last_) - xy(in.veh.pos)), brake = kBrakeShare * cfg.limits.max_accel;
        const double speed = std::min(cfg.return_speed, std::max(kLastStretch, braking_speed(std::max(far - cfg.return_distance, 0.0), cfg.pos_gain, brake)));
        task.look = Task::kToward;
        if (in.flying() && (blocked_ || blind_t_ > 0.5 * kBlindReturn || !along(way_, trail_count(), point, kTrailExact, speed, in, cfg, dt, task))) {
            task = Task{};
            turn_ = static_cast<int>(sign(wrap(last_course_ - in.cam.az)));  // look first where the person was heading
            look_az_ = in.cam.az;
            set_phase(DR_RET_SEARCH);
        }
        task.look = Task::kToward;
        task.az = look_az_;
        task.el = kTrailLook;
        // Close to the last known place the person is probably near it, maybe far below.  But the vehicle has to get there.
        if (blind_t_ > kLookAhead && map.alive(1, t)) ahead_ = 0;
        if (phase_ == DR_RET_TRAIL && far < 2 * cfg.return_distance && ahead_ < 0) {
            if (far > 2.0) look_az_ = std::atan2(last_.y - in.veh.pos.y, last_.x - in.veh.pos.x);
            task.az = look_az_;
            task.el = look_down(in, std::max(far, 0.5 * cfg.return_distance));
        }
    } else if (phase_ == DR_RET_SEARCH) {
        if (phase_t_ >= cfg.search_time) {
            set_phase(DR_RET_FAILED);
            events_ |= DR_EVT_RETURN_FAILED;
        } else {  // two turns, for people farther away and for near ones
            const double turns = 2 * phase_t_ / cfg.search_time;
            task.look = Task::kToward;
            task.az = wrap(look_az_ + turn_ * 2 * kPi * turns);
            task.az_rate = turn_ * 4 * kPi / cfg.search_time;
            task.el = look_down(in, (turns < 1 ? kFarSearch : kNearSearch) * cfg.return_distance);
        }
    }
    return task;
}

// Where the flight controller shall go on its own if the phone fails: a place that is known to be free.
void Mission::update_home(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg) {
    if (in.status != DR_TRACK_TRACKING || !in.have_vehicle) return;
    const double sigma = worst_sigma(in.pos_var[0], in.pos_var[1], in.pos_var[2]);
    const Vec2 rel = xy(in.veh.pos) - xy(in.pos);
    if (sigma > 0.3 * cfg.return_distance || norm(rel) < 0.5) return;
    const Vec2 out = (cfg.return_distance / norm(rel)) * rel;
    const Vec3 home{in.pos.x + out.x, in.pos.y + out.y, in.feet() - cfg.return_height};
    bool free = true;
    map.each([&](const Obstacle& o) {
        if (norm(xy(o.pos) - xy(home)) < cfg.vehicle_radius + cfg.obstacle_margin + o.radius && norm(xy(o.pos) - xy(in.pos)) > 0.7 + o.radius) free = false;
    });
    if (!free) return;
    home_ = home;
    home_valid_ = true;
}

// Seconds to get back to the person from here, on the direct way or on its own.
double Mission::way_back(const PlanInput& in, const Planner& planner, const ObstacleMap& map, const dr_config& cfg, double t) const {
    if (!in.have_vehicle || in.status == DR_TRACK_IDLE) return kNaN;
    const double seen = planner.cruise(xy(in.pos) - xy(in.veh.pos), true, map, cfg, t);
    const double speed = std::max(std::min({cfg.return_speed, in.speed_share * cfg.limits.max_speed_xy, seen}), kUnseen);
    double length = 0, height = in.feet() - in.veh.pos.z - cfg.return_height;
    if (in.tracked()) {
        length = std::fabs(norm(xy(in.veh.pos) - xy(in.pos)) - cfg.return_distance);
        if (phase_ == DR_RET_DIRECT && !planner.route().direct) length = std::max(length, planner.route().length);
    } else if (trail_n_ > 0) {
        // Along the trail from the place on it that is nearest.
        double best = kFar;
        Vec2 before = xy(last_);
        for (int i = trail_n_ - 1; i >= oldest_step(); --i) {
            const Vec2 p = xy(step_at(i));
            length += norm(p - before);
            before = p;
            best = std::min(best, norm(p - xy(in.veh.pos)) + length);
        }
        length = best;
    } else {
        return kNaN;
    }
    return std::min(length / speed, own_eta_) + std::max(height / sink_speed(cfg), -height / cfg.limits.max_speed_up);
}

// Compares the direct way back with the one along the places where the vehicle has been, once a second.
void Mission::weigh_own_way(const PlanInput& in, const Planner& planner, ObstacleMap& map, const dr_config& cfg, double t) {
    if (t - weighed_ < 1.0 && t >= weighed_) return;
    weighed_ = t;
    own_eta_ = kFar;
    own_pays_ = false;
    if (!in.have_vehicle || in.status == DR_TRACK_IDLE) return;
    const Vec3 person = in.tracked() || trail_n_ == 0 ? in.pos : last_, here = in.veh.pos;
    // Where the vehicle has just been held on the direct way, it is not what the sensors should allow that counts.
    if (blind_t_ > kLookAhead && returning() && !own_) held_ = t;
    const bool held = t - held_ < kOwnClosed;
    const double least = held || silent_ > kSilent ? 0.1 * kUnseen : kUnseen, most = std::min(cfg.return_speed, in.speed_share * cfg.limits.max_speed_xy);
    // From high above it comes no closer at first than the camera can look down at the person, and it goes down where it has arrived.
    const double steep = in.tracked() ? std::min(planner.stand_off(in, 1 + 0.5 * in.body_height, 0, 0, cfg.limits), 3.0) : 0.0;
    const auto down = [&](Vec3 p) { return std::max(person.z - p.z - cfg.return_height, 0.0) / sink_speed(cfg); };
    const auto on = [&](Vec3 p) {
        const Vec2 to = xy(person) - xy(p);
        const double far = std::max(norm(to), steep * (person.z - p.z)) - cfg.return_distance;
        return std::max(far, 0.0) / std::max(held ? 0.0 : std::min(most, planner.cruise(to, true, map, cfg, t)), least);
    };
    const double direct = on(here) + down(here), own = map.flown.plan([&](Vec3 p) { return on(p) + down(p); }, std::min(Planner::again(map, t), most));
    own_eta_ = own - down(here);
    if (!returning() || norm(xy(person) - xy(own_for_)) > cfg.return_distance) own_for_ = person, own_least_ = kFar;
    own_pays_ = own_ ? own < direct : own < std::min(kOwnPays * direct, own_least_) - kOwnGain;
    if (own_pays_ && !own_) own_new_ = own;
}

// ------------------------------------------------------------------------------------------------ steps

// Leaning close to the limit means that the wind takes all the thrust there is: fly slower.
void Mission::watch_wind(PlanInput& in, const dr_config& cfg, double dt) {
    if (in.flying()) {
        const double tilt = std::acos(clamp(std::cos(in.veh.roll) * std::cos(in.veh.pitch), -1, 1)), most = cfg.limits.max_tilt;
        leaning_ = tilt > kLeanHigh * most ? leaning_ + dt : 0.0;
        if (leaning_ > 1.0) {
            if (share_ >= 1) events_ |= DR_EVT_WIND_LIMIT;
            share_ = std::max(0.8 * share_, std::min(1 / cfg.limits.max_speed_xy, 1.0));
            leaning_ = 0;
        } else if (tilt < kLeanLow * most) {
            share_ = std::min(1.0, share_ + 0.1 * dt);
        }
    }
    in.speed_share = share_;
}

Task Mission::begin(PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    events_ = 0;
    cut_ = 0;
    if (!in.flying()) dt = 0;  // clocks stand still while the autopilot does not listen
    watch_wind(in, cfg, dt);
    blind_t_ = std::max(blind_t_ + (!blind_ ? -dt : in.veh.vel.z > 0.5 * Planner::kSink ? 0.0 : dt), 0.0);     // on its way down it gets on
    silent_ = cfg.careful && cfg.scan_range > 0 && !map.alive(3, t) ? silent_ + dt : 0.0;
    if (in.status == DR_TRACK_TRACKING) {
        if (trail_n_ == 0 || norm(xy(in.pos) - xy(step_at(trail_n_ - 1))) >= 1.0) trail_[trail_n_++ % kTrail] = {in.pos.x, in.pos.y, in.feet()};
        if (trail_n_ >= 2 * kTrail) trail_n_ -= kTrail;  // the same places in the ring
        last_ = in.pos;
        if (in.course_valid) last_course_ = in.course;
    }

    if (mode_ == DR_MODE_PLAN && go_on_) {
        go_on_ = begun_ = false;
        if (++item_ >= count_) {
            item_ = -1;
            events_ |= DR_EVT_PLAN_DONE;
            stop_plan(DR_MODE_HOLD);
        }
    }
    if (mode_ == DR_MODE_PLAN && !begun_ && in.flying()) begin_item(in, t);
    // Without the scanner, or where nothing sees the way, planned moves end.
    if (mode_ == DR_MODE_PLAN && !returning() && (silent_ > kSilent || blind_t_ > kBlindPlan)) {
        if (silent_ <= kSilent) events_ |= DR_EVT_BLOCKED;
        stop_plan(DR_MODE_RETURN);
    }

    Task task{};
    task.station = &shot_;
    if (mode_ == DR_MODE_SHOT) {
        task.move = Task::kStation;
        task.exact = std::max(1.0, kShotExact * shot_.distance);
    }
    else if (mode_ == DR_MODE_RETURN) task = come_back(in, map, cfg, t, dt);
    else if (mode_ == DR_MODE_PLAN && begun_) task = run_item(in, map, cfg, t, dt);
    task.fresh = fresh_;
    task.replan = replan_;
    fresh_ = replan_ = false;
    return task;
}

void Mission::finish(const PlanInput& in, const Planner& planner, ObstacleMap& map, const dr_config& cfg, double dt, dr_command& cmd) {
    const Route& route = planner.route();
    direct_ = route.direct;
    nearest_ = route.nearest;
    blocked_ = route.blocked;
    blind_ = route.blind;
    aside_ = route.aside;
    kept_ = planner.kept_off();
    if (route.news) events_ |= DR_EVT_BLOCKED;
    if (share_ < 1) cmd.limit_flags |= DR_LIM_TILT;
    cmd.limit_flags |= cut_;
    if (const Vec2 to = route.next - xy(in.veh.pos); !direct_ && norm(to) > 1.0) look_az_ = wrap(std::atan2(to.y, to.x) + route.aside);

    if (returning() && phase_ == DR_RET_DIRECT && cmd.valid) {
        // Averaged, because gusts and the noise of the estimate move both without meaning anything.
        const double w = std::min(1.0, dt / kArrivedTime);
        slow_ = slow_ + w * (xy(in.veh.vel) - slow_);
        slow_rel_ = slow_rel_ + w * (xy(in.veh.vel) - xy(in.vel) - slow_rel_);
        const double left = std::fabs(norm(xy(in.veh.pos) - xy(in.pos)) - cfg.return_distance);
        const bool there = planner.off_station() < std::max(kArrived, 0.12 * cfg.return_distance) || nearest_ ||
                           (std::max(blind_t_, kept_) > kNearBlind && left < 0.6 * cfg.return_distance &&
                            in.feet() - in.veh.pos.z < cfg.return_height + kNearHeight);
        settled_ = there && std::min(norm(slow_), norm(slow_rel_)) < kArrived ? settled_ + dt : 0.0;
        if (settled_ >= kArrivedTime) {
            set_phase(DR_RET_ARRIVED);
            fresh_ = false;
            events_ |= DR_EVT_ARRIVED;
            if (mode_ == DR_MODE_PLAN) {
                item_ = -1;
                events_ |= DR_EVT_PLAN_DONE;
                stop_plan(DR_MODE_HOLD);
            }
        }
    } else {
        slow_ = xy(in.veh.vel);
        slow_rel_ = slow_ - xy(in.vel);
    }
    update_home(in, map, cfg);
    weigh_own_way(in, planner, map, cfg, cmd.t);
    eta_ = way_back(in, planner, map, cfg, cmd.t);
    cmd.mode = mode_;
    cmd.events = events_;
}

void Mission::report(dr_mission_status& out) const {
    out = dr_mission_status{};
    out.mode = mode_;
    out.item = -1;
    if (mode_ == DR_MODE_PLAN && item_ >= 0) {
        out.item = item_;
        out.tag = items_[item_].tag;
        out.item_elapsed = begun_ ? clock_ : 0.0;
        out.item_progress = begun_ ? progress_ : 0.0;
    }
    out.return_phase = returning() ? phase_ : DR_RET_IDLE;
    out.return_eta = eta_;
    out.home_valid = home_valid_;
    out.home_point = home_;
}

}  // namespace dragon
