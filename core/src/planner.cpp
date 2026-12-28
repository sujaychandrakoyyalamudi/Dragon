#include "planner.hpp"

namespace dragon {
namespace {

constexpr double kStationMargin = 1.15;    // stations stay this factor outside min_distance
constexpr double kBrakeShare = 0.6;        // share of max_accel planned for braking and for flying a circle
constexpr double kVehicleLag = 0.4;        // s, velocity response of the vehicle (ArduCopter SITL, both sizes)
constexpr double kReaction = 1.5;          // s from the moment a person stops until the vehicle brakes
constexpr double kSmooth = 0.4;            // s, time constant of the velocity command
constexpr double kWindTime = 6.0;          // s, average of the lean that resists the wind
constexpr double kPushTime = 0.3;          // s, average of the lean and of the acceleration that it gives
constexpr double kGustFrom = 0.6;          // share of the lean limit in use from which on upwind of the subject is risky
constexpr double kGustRoom = 2.0;          // extra distance there at full use of the lean limit, in min_distance
constexpr double kSweepAngle = deg(30), kSweepRate = deg(20);
constexpr double kOverhead = deg(20), kAside = deg(25);     // line of sight from the vertical: where the yaw stops, and where it starts again
constexpr double kRoundRate = deg(60);      // turning round to find somebody below
constexpr double kTrimGain = 0.5, kTrimMax = 0.15, kCradleLag = 0.2;
constexpr double kGravity = 9.81;

constexpr double kChord = deg(50);         // part of an arc around the subject that counts as a straight way
constexpr double kCornerCut = 0.3;         // m off a corner of the way
constexpr double kBackOut = 0.5;           // m/s, away from something that is too close
constexpr double kGiveWay = 1.0;           // m/s, out of the circle of somebody else, on top of their own speed
constexpr double kDetour = 2.0;            // times the speed that somebody asks for, to get out of their way past something else
constexpr double kObstacleGain = 1.5;      // 1/s, room to an obstacle -> speed; critically damped with kVehicleLag
constexpr double kTouch = 0.3;             // m between the propellers and an obstacle when all margin is used up
constexpr double kDrifting = 0.3;          // m/s: whoever comes closer to an obstacle more slowly does not have to fly over it or under it
constexpr double kInner = 0.6;             // of the margin between the propellers and an obstacle: to get out of that comes before the person's circle
constexpr double kBackBlind = 0.2;         // m/s, out of it also where nothing sees: the vehicle was there before it drifted
constexpr double kUnseen = 0.5;            // of obstacle_margin: what stays between the propellers and the end of what was looked at
constexpr double kUnder = 0.1;             // m below the vehicle and above its scanner that have to be seen free as well
constexpr double kNear = 2.5;              // m from the vehicle: how far away its first look at a new way may begin
constexpr double kGlanceTime = 0.1;        // s between two of them
constexpr double kNodTime = 1.5;           // s that a nod takes
constexpr double kNodFirst = 0.4, kNodLast = 1.1;      // s from its beginning to its two looks, at most
constexpr double kNodGain = 0.85;          // of the speed: with so much from others there is no nod for the rest
constexpr double kNodPush = 1.5;           // of max_accel: the most that a nod may use
constexpr double kNodMore = 1.15;          // for turbulence
constexpr double kNodFollow = 0.4;         // least share of so quick a change of speed that the vehicle follows; ArduCopter SITL: 0.8
constexpr double kNodAhead = 3.5;          // m: a nod begins when the vehicle has seen less than that of its way.  The earlier, the gentler
constexpr double kSinkGap = 0.5;           // m between the vehicle and something that it passes over on its way down, unseen; the scanner's own error included
constexpr double kSteepest = 0.3;          // of the way down in flight, also where the scan plane is steeper
constexpr double kHover = 0.5;             // m/s; slower than that the vehicle may sink on the spot
constexpr double kBlind = 0.1;             // m/s, holding rather than flying
constexpr double kInPlace = 0.3;           // m/s: who wants no more than that is where they should be, and only keeps the place
constexpr double kOver = 0.25, kOverPoint = 1.5;       // of the distance to the person, and m from a way-point: so near its place the vehicle
constexpr double kVain = 4.5, kVainWay = 2.0;     // s of nodding for less than so many m: then it goes down for as long, if it has to
                                           // goes down first, if it has to
constexpr double kCore = 0.75;             // share of the clearance that things above and below have to keep to the side, so that a wall
                                           // alongside does not stop a climb; more than 1 / sqrt(2): diagonally the full clearance stays
constexpr double kDipTime = 1.0;           // s, average of the vehicle's attitude for the scan plane
constexpr double kNoticed = 0.1;           // m/s less than it would climb: then the ceiling is worth a word
constexpr double kTooLow = 0.8;            // of min_agl: nearer to the ground it does not go on where it must not climb any more

Vec2 xy(Vec3 v) { return {v.x, v.y}; }

// Horizontal acceleration that the thrust of a leaning vehicle in level flight gives.
Vec2 lean_acceleration(const dr_vehicle_state& s) {
    const double cr = std::cos(s.roll), sr = std::sin(s.roll), cp = std::cos(s.pitch), sp = std::sin(s.pitch);
    const double forward = -cr * sp, right = sr, up = std::max(cr * cp, 0.2);
    return (kGravity / up) * Vec2{forward * std::cos(s.yaw) - right * std::sin(s.yaw), forward * std::sin(s.yaw) + right * std::cos(s.yaw)};
}

// Closest velocity to `wanted` in the speed disc that keeps the first n barriers, those from `from` on relaxed by
// `slack`.  False if there is none.  Takes in the most violated barrier until all are kept: the closest velocity lies on
// its boundary then.  Should more of them meet in one point than there is room for, the answer is to stop.
bool closest(Vec2 wanted, const Barrier* c, int n, int from, double slack, double vmax, Vec2& v) {
    constexpr double kTolerance = 1e-7;
    const auto bound = [&](int i) { return c[i].b + (i >= from ? slack : 0.0); };
    v = norm(wanted) > vmax ? (vmax / norm(wanted)) * wanted : wanted;
    int used[64], k = 0;
    for (int round = 0; round < 500; ++round) {
        int i = -1;
        double worst = kTolerance;
        for (int j = 0; j < n; ++j) {
            const double excess = dot(c[j].a, v) - bound(j);
            if (excess > worst) { worst = excess; i = j; }
        }
        if (i < 0) return true;
        const Vec2 a = c[i].a, along{-a.y, a.x};
        const double b = bound(i), half = vmax * vmax - b * b;
        if (half < 0) return false;
        double lo = -std::sqrt(half), hi = -lo;
        for (int m = 0; m < k; ++m) {
            const double slope = dot(c[used[m]].a, along), room = bound(used[m]) - b * dot(c[used[m]].a, a);
            if (std::fabs(slope) < 1e-9) { if (room < -kTolerance) return false; }
            else if (slope > 0) hi = std::min(hi, room / slope);
            else lo = std::max(lo, room / slope);
        }
        if (lo > hi + kTolerance) return false;
        v = b * a + clamp(dot(along, wanted), lo, std::max(lo, hi)) * along;
        if (k == 64) {  // those that do not touch the new velocity are not needed to go on
            k = 0;
            for (int m : used)
                if (dot(c[m].a, v) > bound(m) - 10 * kTolerance) used[k++] = m;
            if (k > 60) break;
        }
        used[k++] = i;
    }
    v = {0, 0};
    return true;
}

}  // namespace

Vec2 closest_allowed(Vec2 wanted, Barrier* c, int n, double vmax, uint32_t& flags) {
    Vec2 v{0, 0}, found;        // the slowest that keeps all groups so far
    double worth = kBackOut;    // m/s that it may take to get past something else out of the way of a person or back into the geofence
    for (int from = 0, to = 0; from < n; from = to) {
        double least = 0, asked = 0;
        for (; to < n && c[to].group == c[from].group; ++to) least = std::min(least, c[to].b), asked = std::max(asked, c[to].asks);
        // Out from between two obstacles, or two people, it would have to shoot forwards, and sideways where somebody walks at it in front of a
        // wall: together they are not worth more speed than one of them alone, and a detour no more than twice that.
        if (c[from].flag != DR_LIM_OBSTACLE) worth = std::max(worth, kDetour * asked);
        const bool detour = c[from].flag == DR_LIM_MIN_DISTANCE || c[from].flag == DR_LIM_GEOFENCE;
        const double fastest = std::min(std::max({norm(v) + 1e-6, detour ? worth : asked, kBackOut}), vmax);
        if (closest({0, 0}, c, to, from, 0, fastest, found)) { v = found; continue; }
        double lo = 0, hi = vmax - least;
        for (int i = 0; i < 40; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (closest({0, 0}, c, to, from, mid, fastest, found)) hi = mid, v = found;
            else lo = mid;
        }
        for (int i = from; i < to; ++i) c[i].b = std::max(c[i].b, dot(c[i].a, v));
    }
    if (closest(wanted, c, n, n, 0, vmax, found)) v = found;    // it can fail when they leave no more than one point
    if (norm(v - wanted) > 1e-9)
        for (int i = 0; i < n; ++i)
            if (dot(c[i].a, v) > c[i].b - 1e-6) flags |= c[i].flag;
    return v;
}

double stopping_speed(double room, double accel, double react) {
    return room > 0 ? accel * (std::sqrt(react * react + 2 * room / accel) - react) : 0.0;
}

double corner_speed(double bend, double far, double accel) { return std::sqrt(2 * accel * (kCornerCut / std::max(bend * bend, 1e-4) + far)); }

// The cradle cannot look straight down, even less when the vehicle leans away from the subject or sideways.  From `h` m above them it
// stands off so far to have the subject at that place in the picture.
double Planner::stand_off(const PlanInput& in, double h, double frame_x, double frame_y, const dr_limits& lim) const {
    const Vec2 rel = xy(in.veh.pos) - xy(in.pos);
    const double d = norm(rel);
    const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)}, side{-out.y, out.x};
    const double away = dot(out, lean_) + std::sqrt(lean_var_), across = dot(side, lean_);
    const double axis = cradle_elevation(std::atan2(across, std::hypot(kGravity, away)), std::atan2(away, kGravity), lim.cam_elevation_min);
    const double spread = std::sqrt(1 + sq(frame_x) / (1 + sq(frame_y)));
    const double steep = std::asin(clamp(std::sin(std::max(axis - std::atan(frame_y), -kPi / 2)) / spread, -1, 1));
    const double above = h - 0.5 * in.body_height;
    return above <= 0 ? 0 : steep < -0.05 ? above / std::tan(-steep) : kFar;
}

// Velocity that holds or approaches the station around the subject.
Planner::Wish Planner::follow(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, double fastest,
                              bool goal_taken, uint32_t& flags) {
    const dr_limits& lim = cfg.limits;
    Station& s = *task.station;
    const dr_shot& shot = s.shot;
    const Vec2 rel = xy(in.veh.pos) - xy(in.pos), vs = xy(in.vel);
    const double d = norm(rel), h = in.feet() - in.veh.pos.z;
    const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
    const Vec2 side{-out.y, out.x};
    const double bearing = std::atan2(out.y, out.x);
    const double brake = kBrakeShare * lim.max_accel, brake_z = kBrakeShare * lim.max_accel_z;

    // A height beyond the limits is kept in mind, because the owner may release it later.
    const auto allowed = [&](double height) { return clamp(height, lim.min_height, lim.max_height); };
    if (!s.resolved) {
        s.distance = std::isfinite(shot.distance) ? shot.distance : d;
        s.height = std::isfinite(shot.height) ? shot.height : allowed(h);
        s.azimuth = shot.azimuth;
        s.resolved = true;
    }
    if (shot.azimuth_ref == DR_AZ_COURSE && !std::isfinite(s.azimuth) && in.course_valid) s.azimuth = wrap(bearing - in.course);
    if (shot.azimuth_ref == DR_AZ_WORLD && !std::isfinite(s.azimuth)) s.azimuth = bearing;

    const double view = stand_off(in, std::max(h, allowed(s.height)), shot.frame_x, shot.frame_y, lim);

    double turn = 0;  // angle still to go around the subject
    if (std::isfinite(s.azimuth) && (shot.azimuth_ref == DR_AZ_WORLD || (shot.azimuth_ref == DR_AZ_COURSE && in.course_valid)))
        turn = steady_turn(wrap(s.azimuth + (shot.azimuth_ref == DR_AZ_COURSE ? in.course : 0) - bearing), s.turn_dir);

    // An orbit cannot be flown faster than the vehicle can turn its velocity vector.
    const double side_max = std::min(std::sqrt(brake * std::max(d, 1.0)), fastest);
    const double d_min = kStationMargin * lim.min_distance, d_max = lim.max_distance;
    double rd = shot.distance_rate, rh = shot.height_rate;
    double ra = clamp(shot.azimuth_rate, -side_max / std::max(d, 1.0), side_max / std::max(d, 1.0));
    const bool active = in.tracked() && t >= s.since && (shot.duration <= 0 || s.clock < shot.duration);
    // Wait for a vehicle that falls more than two seconds behind the moving station, unless the station is inside an
    // obstacle: then it has to come out on the other side.
    const auto late = [](double error, double rate) { return rate != 0 && error * sign(rate) > 1.0 + 2 * std::fabs(rate); };
    const bool behind = !goal_taken && (late(std::max(s.distance, view) - d, rd) || late(allowed(s.height) - h, rh) || late(d * turn, d * ra));
    const uint32_t too_high = top_flags(cfg), too_low = DR_LIM_HEIGHT;
    if (rh > 0 ? s.height >= lim.max_height : rh < 0 && s.height <= lim.min_height) {  // the rest of the move goes on
        if (active) flags |= rh > 0 ? too_high : too_low;
        rh = 0;
    }
    if (active && !behind) {
        s.clock += dt;
        s.distance += rd * dt;
        if (rh != 0) s.height = allowed(s.height + rh * dt);
        s.azimuth = wrap(s.azimuth + ra * dt);  // NaN stays NaN
    } else {
        rd = rh = ra = 0;
    }
    if (s.distance <= d_min) { flags |= s.distance < d_min ? DR_LIM_MIN_DISTANCE : 0; s.distance = d_min; rd = std::max(rd, 0.0); }
    if (s.distance >= d_max) { flags |= s.distance > d_max ? DR_LIM_MAX_DISTANCE : 0; s.distance = d_max; rd = std::min(rd, 0.0); }
    const double height = allowed(s.height);
    if (height != s.height) { flags |= s.height > height ? too_high : too_low; rh = 0; }

    if (shot.azimuth_ref == DR_AZ_FREE) ra = 0;
    // Behind a moving subject the vehicle needs room to stop when the subject does, like a car behind another one.
    // Upwind of the subject it needs room for gusts it cannot resist, which push it closer.
    const double closing = std::max(-dot(out, vs), 0.0), against = norm(lean_);
    const double load = (against + 2 * std::sqrt(lean_var_)) / (kGravity * std::tan(lim.max_tilt));
    const double upwind = clamp((load - kGustFrom) / (1 - kGustFrom), 0, 1) * std::max(dot(out, lean_), 0.0) / std::max(against, 0.1);
    const double room = kReaction * closing + sq(closing) / (2 * lim.max_accel) + kGustRoom * lim.min_distance * upwind;
    double wanted = std::min(std::max({s.distance, lim.min_distance + room, view}), d_max);
    if (wanted > s.distance) flags |= view > lim.min_distance + room ? DR_LIM_CAM_RANGE : DR_LIM_MIN_DISTANCE;
    const auto around = [&](double angle, double far) { return xy(in.pos) + far * Vec2{std::cos(bearing + angle), std::sin(bearing + angle)}; };
    const Vec2 there = around(turn, 1) - xy(in.pos);
    const double seen = std::max(std::min(space.in_view(there, wanted, in.veh.pos.z), space.in_view(there, wanted, in.feet() - std::min(height, task.lowest))), d_min);
    if (seen < wanted) { wanted = seen; flags |= DR_LIM_OBSTACLE; }
    const double v_side = clamp(braking_speed(std::min(d, wanted) * turn, cfg.pos_gain, brake) + d * ra, -side_max, side_max);
    // The vehicle's velocity lags; on an arc that would carry it outwards.
    const double v_out = braking_speed(wanted - d, cfg.pos_gain, brake) + rd - kVehicleLag * sq(v_side) / std::max(d, 1.0);

    Wish w{};
    w.up = -cfg.vel_feedforward * in.vel.z + braking_speed(height - h, cfg.pos_gain, brake_z) + rh;
    const Vec2 goal = around(turn, wanted);
    w.goal = {goal.x, goal.y, in.feet() - std::min(height, task.lowest)};
    w.via = std::fabs(turn) > kChord ? around(sign(turn) * kChord, d) : goal;
    off_flat_ = std::hypot(wanted - d, d * turn);
    off_ = std::hypot(off_flat_, height - h);

    // Matching the subject's speed comes first, corrections get what is left of the speed limit.
    Vec2 ff = cfg.vel_feedforward * vs;
    const Vec2 fix = v_out * out + v_side * side;
    if (norm(ff) > fastest) ff = (fastest / norm(ff)) * ff;
    double share = 1;
    if (norm(ff + fix) > fastest) {
        const double a = dot(fix, fix), b = dot(ff, fix), c = dot(ff, ff) - sq(fastest);
        share = clamp((-b + std::sqrt(std::max(b * b - a * c, 0.0))) / a, 0, 1);
        flags |= DR_LIM_SPEED;
    }
    w.v = ff + share * fix;

    // Largest distance and height are framing limits, not safety limits: they stay subject to the slew limit.
    const double drift = dot(out, w.v - vs) - braking_speed(d_max - d, cfg.pos_gain, brake);
    if (drift > 0) { w.v = w.v - drift * out; flags |= DR_LIM_MAX_DISTANCE; }
    const double top = -in.vel.z + braking_speed(lim.max_height - h, cfg.pos_gain, brake_z);
    if (w.up > top) { w.up = top; flags |= DR_LIM_HEIGHT; }
    return w;
}

// Replaces the wish by a way round or over what is between the vehicle and its goal.
void Planner::go_round(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, double fastest, Wish& w) {
    const double moving = task.move == Task::kStation ? norm(xy(in.vel)) : 0.0;  // the goal moves with the subject
    route_ = navigator_.find(t, in.veh, w.goal, w.via, space, moving * dt, space.radius + task.exact, task.move == Task::kPoint, pinned_ > 1.0,
                             cfg.stuck_time);
    const double brake = kBrakeShare * cfg.limits.max_accel, brake_z = kBrakeShare * cfg.limits.max_accel_z;
    if (route_.over) w.up = braking_speed(in.veh.pos.z - std::min(route_.level, w.goal.z), cfg.pos_gain, brake_z);
    if (route_.direct && !(route_.over && task.move == Task::kPoint)) return;  // a way-point far below leaves no speed for going there
    if (route_.blocked) w.up = -braking_speed(std::max(space.top - in.veh.pos.z, 0.0), cfg.pos_gain, brake_z);    // no higher than allowed while it waits
    const Vec2 to = route_.next - xy(in.veh.pos);
    const double far = norm(to);
    double speed = std::min(fastest, braking_speed(route_.length, cfg.pos_gain, brake) + moving);
    if (route_.length > far + 0.5) speed = std::min(speed, corner_speed(route_.bend, far, brake));
    w.v = far > 0.05 ? (speed / far) * to : Vec2{0, 0};
}

// How far the way in the direction u is known to be free of things that stand and end somewhere between the vehicle's lowest point
// and the plane of its scanner, or, `high`, of things that hang down to there.  Only what reaches into the plane is seen, so the plane
// has to have lain below the vehicle there a moment ago, or above it: because the vehicle leaned that way, or because it was lower or higher.
double Planner::swept(Vec2 u, bool high, const dr_vehicle_state& veh, const dr_config& cfg) const {
    const double clear = cfg.vehicle_radius + cfg.obstacle_margin, room = std::min(clear, std::isfinite(veh.agl) ? veh.agl - cfg.obstacle_ground : kFar);
    double far = 0;
    for (bool more = true; more;) {
        more = false;
        for (int i = 0; i < std::min(glances_, kGlances); ++i) {
            const Glance& g = glance_[i];
            const Vec2 since = xy(veh.pos) - xy(g.at);
            const double along = dot(since, u), slope = dot(g.dip, u), reach = sq(cfg.scan_range) - dot(since, since) + sq(along);
            if (reach <= 0 || glance_t_ - g.t > kLooked) continue;
            // x m ahead on the way the plane was `height` - slope * x above the vehicle's present lowest point.
            // A climb since then does not count for what hangs there: nothing looks up, and the owner has released it.
            const double sunk = veh.pos.z - g.at.z, height = (high ? std::max(sunk, 0.0) : sunk) + cfg.scan_height - dot(g.dip, since);
            double lo = 0, hi = std::sqrt(reach) - along;
            const auto where = [&](double a, double b) {  // a * x >= b
                if (std::fabs(a) < 1e-4) hi = b > 0 ? 0 : hi;
                else if (a > 0) lo = std::max(lo, b / a);
                else hi = std::min(hi, b / a);
            };
            where(slope - cfg.scan_lean, height + cfg.scan_lean * along + (high ? -cfg.scan_height - clear : kUnder));
            where(-slope, (high ? cfg.scan_height + kUnder : -room) - height);
            if (lo <= std::max(far, kNear) && hi > std::max(lo, far) + 1e-3) { far = hi; more = true; }
        }
    }
    return far;
}

namespace {
// m from the vehicle's middle to the end of what was looked at: that is where it has to be able to stop.
double unseen_gap(const dr_config& cfg) { return cfg.vehicle_radius + kUnseen * cfg.obstacle_margin; }
double stop(double room, const dr_config& cfg) { return stopping_speed(room, cfg.obstacle_brake, cfg.obstacle_react); }
}  // namespace

// The scanner sees one plane, fixed to the airframe.  Where it goes down ahead, it counts as far as it stays in the layer that has to be
// free, and above the ground.
double Planner::scan_reach(Vec2 u, const dr_vehicle_state& veh, const dr_config& cfg) const {
    const double down = dot(dip_, u), room = std::min(cfg.vehicle_radius + cfg.obstacle_margin, std::isfinite(veh.agl) ? std::max(veh.agl - cfg.obstacle_ground, 0.0) : kFar);
    return down > 0 ? std::min(cfg.scan_range, room / std::max(down, 1e-3)) : cfg.scan_range;
}

// Largest speed in the direction u that lets the vehicle stop `stop_short` m before anything that the sensors which look all round may see.
// `pushed`: there is no time to look at the whole height of the way, what reaches into the plane has to do.
double Planner::around(Vec2 u, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short, bool pushed) const {
    double most = map.alive(0, t) ? stop(cfg.sense_range - stop_short, cfg) : 0;
    if (map.alive(3, t)) {
        double seen = std::min(stop(scan_reach(u, in.veh, cfg) - stop_short, cfg), pushed ? kFar : nodding(cfg));
        if (seen > most && !pushed) seen = std::min(seen, stop(std::min(swept(u, false, in.veh, cfg), swept(u, true, in.veh, cfg)) - unseen_gap(cfg), cfg));
        most = std::max(most, seen);
    }
    return most;
}

// Acceleration that lets the plane go below the way `from` m ahead, or above it.
double Planner::nod_push(bool high, double from, Vec2 u, const dr_config& cfg) const {
    const double lean = dot(lean_, u) / norm(u);
    return kNodMore * (high ? kGravity * kUnder / from + lean : kGravity * ((cfg.scan_height + kUnder) / from + cfg.scan_lean) - lean);
}

// Speed that a vehicle can keep up with nothing but the scanner.  No steady attitude shows it what stands there and what hangs there as well,
// so it nods all the time, and flies on what it has seen until the next look.  A tenth less, because some looks come late.
double Planner::nodding(const dr_config& cfg) {
    return 0.9 * std::min(stop(cfg.scan_range - cfg.vehicle_radius - cfg.obstacle_margin, cfg),
                          stopping_speed(cfg.scan_range - unseen_gap(cfg), cfg.obstacle_brake, cfg.obstacle_react + kNodTime));
}

// Where the wind or its speed keep the vehicle from seeing the whole height of its way, it has to nod now and then: it holds back
// for a moment and pushes forward for another, so that the scan plane rises ahead and dips; or the other way round.
void Planner::nod(Vec2 wanted, double up, const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    if (nod_ > 0) {
        const double push = norm(nod_push_), lay = dot(lay_, nod_push_) / push;
        const double lean = dot(lean_, nod_push_) / push;
        nod_got_ = std::max(nod_got_, nod_high_ ? lean - kGravity * lay : kGravity * lay - lean);
        nod_ += dt;
        if (nod_ > kNodTime + 0.5 * dt) {
            nod_ = 0;
            const double followed = nod_got_ * follow_ / push;      // of the push / follow_ that was asked for
            if (norm(v_ - nod_from_) < 0.1) follow_ = clamp(follow_ + 0.5 * (followed - follow_), kNodFollow, 1);   // else it leaned for that too
        }
    }
    if (nod_ > 0 || !cfg.careful || norm(wanted) < 0.4 || !map.alive(3, t)) return;
    const Vec2 u = (1 / norm(wanted)) * wanted;
    const double speed = std::min(norm(wanted), nodding(cfg)), most = kNodPush * cfg.limits.max_accel;
    if (std::max(task.known, onward(wanted, up, in, map, cfg, t, unseen_gap(cfg))) >= kNodGain * speed) return;     // seen by others
    const double needed = unseen_gap(cfg) + speed * cfg.obstacle_react + sq(speed) / (2 * cfg.obstacle_brake);
    // One nod shows both.  The look that takes more comes last, when the vehicle has got into the swing.
    nod_high_ = nod_push(true, kNear, u, cfg) > nod_push(false, kNear, u, cfg);
    double push = 0;
    bool due = false;
    for (const bool high : {false, true}) {
        const double left = swept(u, high, in.veh, cfg) - (high == nod_high_ ? kNodLast : kNodFirst) * std::max(dot(u, xy(in.veh.vel)), 0.0);
        if (left < std::max(needed, kNodAhead)) {
            if (nod_push(high, kNear, u, cfg) > most) return;
            due = true;
        }
        push = std::max(push, std::min(nod_push(high, clamp(left, 0.8 * kNear, kNodAhead), u, cfg), most));
    }
    if (!due) return;
    nod_ = dt;
    nod_push_ = push * u;
    nod_from_ = v_;
    nod_got_ = 0;
}

// The same along `way` (NED) for the depth camera, which looks to one side only, and for places where the vehicle has been.
double Planner::ahead(Vec3 way, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short) {
    const Vec3 u = (1 / norm(way)) * way;
    double most = 0;
    if (map.alive(1, t) && in.have_camera && dot(u, in.cam.f) >= std::cos(cfg.depth_half_fov))
        most = stopping_speed(cfg.depth_range - stop_short, cfg.obstacle_brake, cfg.obstacle_react);
    if (most < std::min(norm(way), again(map, t)))
        most = std::max(most, std::min(again(map, t), stopping_speed(map.flown.reach(in.veh.pos, u), cfg.obstacle_brake, cfg.obstacle_react)));
    return most;
}

// The horizontal share of that for a vehicle that climbs with `up` m/s.  Where it sinks along a steeper way than kSteepest it is as good
// as standing (careful_sink), and flies on along a flatter one.
double Planner::onward(Vec2 v, double up, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short) {
    const double flat = norm(v);
    const Vec3 way{v.x, v.y, -up}, flatter{v.x, v.y, kSteepest * flat};
    const double most = ahead(way, in, map, cfg, t, stop_short) * flat / norm(way);
    return way.z > flatter.z ? std::max(most, ahead(flatter, in, map, cfg, t, stop_short) * flat / norm(flatter)) : most;
}

// Largest horizontal speed in the direction of v, for a vehicle that climbs with `up` m/s; 0 when it does not know what is there.
double Planner::sight(Vec2 v, double up, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short, bool pushed) const {
    const double flat = norm(v);
    if (!cfg.careful || flat < 1e-6) return kFar;
    double most = around((1 / flat) * v, in, map, cfg, t, stop_short, pushed);
    if (most < flat) most = std::max(most, onward(v, up, in, map, cfg, t, stop_short));
    // Both together: what reaches into the scanner's plane is seen from afar, and only the rest has to be seen by the camera.
    if (most < flat && map.alive(3, t)) most = std::max(most, std::min(stop(scan_reach((1 / flat) * v, in.veh, cfg) - stop_short, cfg), onward(v, up, in, map, cfg, t, std::min(stop_short, unseen_gap(cfg)))));
    return most;
}

double Planner::cruise(Vec2 u, bool looking, const ObstacleMap& map, const dr_config& cfg, double t) const {
    if (!cfg.careful || norm(u) < 1e-6) return kFar;
    const double clear = cfg.vehicle_radius + cfg.obstacle_margin;
    const bool scans = map.alive(3, t);
    double most = map.alive(0, t) ? stop(cfg.sense_range - clear, cfg) : 0.0;
    if (looking && map.alive(1, t)) {
        dr_vehicle_state high{};
        high.agl = kFar;
        const double afar = scans ? stop(scan_reach((1 / norm(u)) * u, high, cfg) - clear, cfg) : 0.0;
        most = std::max({most, stop(cfg.depth_range - clear, cfg), std::min(afar, stop(cfg.depth_range - unseen_gap(cfg), cfg))});
    }
    if (scans && std::max(nod_push(false, kNear, u, cfg), nod_push(true, kNear, u, cfg)) < kNodPush * cfg.limits.max_accel)
        most = std::max(most, nodding(cfg));
    return most;
}

// Fastest way down where nothing but the scanner looks.  Whatever the vehicle would pass over with less than kSinkGap to spare has to come
// into its view at full range, so the way has to be flatter than its plane.  Slowly the vehicle may sink on the spot, but not while it
// nods: a look at what stands there counts for the height that the vehicle had, and it would never get on.
double Planner::careful_sink(Vec2 v, const PlanInput& in, const Space& space, const dr_config& cfg, double t) const {
    const double speed = norm(v), down = speed > 1e-6 ? dot(dip_, v) / speed : 0;
    const double slope = space.map.alive(3, t) && cfg.scan_range > 0 ? down - (cfg.vehicle_radius + kSinkGap) / cfg.scan_range : 0.0;
    const bool looks = nod_ > 0 && in.veh.pos.z > space.top - kInPlace;     // above the height that it may have it goes down first
    return std::max(clamp(slope, 0, kSteepest) * speed, looks ? 0.0 : kSink * (1 - speed / kHover));
}

// The same where the depth camera looks as well, for a vehicle that flies with v and wants to go along `way` with `up` m/s.  Where that is
// steeper than the camera sees, it goes along the flatter way that onward() reckons with: both have to go together.
double Planner::sinking(Vec2 way, double up, Vec2 v, const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t) const {
    const Vec3 down{way.x, way.y, -up}, flatter{way.x, way.y, kSteepest * norm(way)};
    double seen = ahead(down, in, space.map, cfg, t, space.radius) * down.z / norm(down);
    if (down.z > flatter.z && flatter.z > 0)
        seen = std::max(seen, std::min(ahead(flatter, in, space.map, cfg, t, space.radius) * flatter.z / norm(flatter), kSteepest * norm(v)));
    return std::max(careful_sink(v, in, space, cfg, t), seen) + downhill(in, task);
}

// Downhill it goes down with the person.
double Planner::downhill(const PlanInput& in, const Task& task) { return task.move == Task::kStation && in.expected() ? std::max(in.vel.z, 0.0) : 0.0; }

namespace {
// Speed at which a limit may be approached.  The vehicle answers late, so the way it flies until then is taken off the room that is
// left.  Without a subject the vehicle only has to stop: the fixed limits never push it.
double approach(double room, double closing, double gain, double accel, bool push) {
    const double s = braking_speed(room - kVehicleLag * std::max(closing, 0.0), gain, accel);
    return push ? s : std::max(s, 0.0);
}
double towards(double room, double closing, double gain, double accel) {
    room -= kVehicleLag * std::max(closing, 0.0);
    return room < 0 ? -std::min(kBackOut, -room) : braking_speed(room, gain, accel);
}
// Obstacles beside the vehicle: the same, and never faster than the speed cap for something first seen at that distance.
double beside(double room, double closing, const dr_config& cfg) {
    return std::min(towards(room, closing, kObstacleGain, cfg.obstacle_brake), room > 0 ? stop(room, cfg) : kFar);
}
}  // namespace

namespace {
// Direction from a person to the vehicle.  Right above them it is the one from which the camera looks.
Vec2 away_from(const PlanInput& in, Vec2 person) {
    const Vec2 rel = xy(in.veh.pos) - person;
    const double d = norm(rel);
    return d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
}
Vec2 away_from(const PlanInput& in) { return away_from(in, xy(in.pos)); }
// Radius of their circle on that side, with an allowance for the error of their place.
double circle(const double (&v)[3], Vec2 out, const dr_limits& lim) {
    const double var = sq(out.x) * v[0] + 2 * out.x * out.y * v[1] + sq(out.y) * v[2];
    return lim.min_distance + std::min(std::sqrt(std::max(var, 0.0)), 0.1 * lim.min_distance);
}
double circle(const PlanInput& in, Vec2 out, const dr_limits& lim) { return circle(in.pos_var, out, lim); }
double circle(const Bystander& p, Vec2 out, const dr_limits& lim) { return circle(p.var, out, lim) + p.error; }
}  // namespace

enum { kOffInner, kNoCloser, kNotInto, kPerson, kGivesWay, kOff, kFence };      // groups of horizontal limits, the most important first

// Fills barrier_ with the horizontal limits and says how many there are.  Keeping out of the inner part of the margin around obstacles comes
// first, because the position drifts: from between several of them the vehicle makes for the middle.  Then not getting closer to an obstacle
// at all; not the other way round, or it could not leave a corner any more, where every way out leads closer to some place on one of the walls.
// Then nobody else is approached inside their keep-out radius: that the vehicle can always do, it only has to stay where it is.  Then the
// keep-out radius of the subject, then giving way to the others, then getting away from an obstacle altogether, then the geofence.
int Planner::barriers(const PlanInput& in, const Space& space, const dr_config& cfg) {
    const dr_limits& lim = cfg.limits;
    const Vec2 pos = xy(in.veh.pos), measured = xy(in.veh.vel);
    const double brake = kBrakeShare * lim.max_accel;
    int n = 0;
    const auto obstacles = [&](int group) {
        space.each([&](const Obstacle& o) {
            const Vec2 to = xy(o.pos) - pos;
            const double far = norm(to), apart = std::fabs(o.pos.z - in.veh.pos.z), r = space.radius + o.radius;
            if (apart >= r || far < apart || far < 0.05) return;
            const Vec2 a = (1 / far) * to;
            const double b = beside(far - r + (group == kOffInner ? (1 - kInner) * (space.radius - cfg.vehicle_radius) : 0.0), dot(a, measured), cfg);
            if (group == kOff ? b < 0 : b < lim.max_speed_xy) barrier_[n++] = {a, group == kNoCloser ? std::max(b, 0.0) : b, DR_LIM_OBSTACLE, group, group == kNoCloser ? 0.0 : std::max(-b, 0.0)};
        });
    };
    const auto others = [&](int group) {
        for (int i = 0; i < in.other_count; ++i) {
            const Bystander& p = in.others[i];
            const Vec2 out = away_from(in, p.pos);
            // Behind somebody who walks it needs room to stop when they do, see follow().  But how fast they walk is a guess from a few pictures:
            // the vehicle comes no closer to them than to somebody who stands there.
            const double pace = dot(out, p.vel), ahead = std::max(-pace, 0.0), room = norm(pos - p.pos) - circle(p, out, lim);
            const auto needs = [&](double away, double left) {
                return away - std::max(approach(left, away - dot(out, measured), cfg.pos_gain, brake, true), -kGiveWay);
            };
            const double need = needs(pace, room - kReaction * ahead - sq(ahead) / (2 * lim.max_accel));
            const double least = std::max(need, needs(std::max(pace, 0.0), room));
            if (group == kNotInto && least > -lim.max_speed_xy) barrier_[n++] = {-1.0 * out, std::max(-least, 0.0), DR_LIM_BYSTANDER, group, 0};
            if (group == kGivesWay && need > 0 && p.seen) barrier_[n++] = {-1.0 * out, -need, DR_LIM_BYSTANDER, group, need};
        }
    };
    obstacles(kOffInner);
    obstacles(kNoCloser);
    others(kNotInto);
    if (space.keep_out > 0) {
        const Vec2 out = away_from(in);
        const double away = dot(out, xy(in.vel)), room = norm(pos - xy(in.pos)) - circle(in, out, lim);
        double need = away - approach(room, away - dot(out, measured), cfg.pos_gain, brake, true);
        if (!in.tracked()) need = std::min(need, 0.0);  // it does not give way to somebody who may not be there
        barrier_[n++] = {-1.0 * out, -need, DR_LIM_MIN_DISTANCE, kPerson, std::max(need, 0.0)};
    }
    others(kGivesWay);
    obstacles(kOff);
    const double r = norm(pos);
    if (r > 0.1) {
        const double b = approach(lim.max_radius_from_home - r, dot(pos, measured) / r, cfg.pos_gain, brake, in.tracked());
        barrier_[n++] = {(1 / r) * pos, b, DR_LIM_GEOFENCE, kFence, std::max(-b, 0.0)};
    }
    return n;
}

// Applies all safety limits.  They may override the slew limit.
void Planner::keep_clear(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, Vec2& v, double& up,
                         uint32_t& flags) {
    const dr_limits& lim = cfg.limits;
    const bool tracked = in.tracked();
    const Vec2 pos = xy(in.veh.pos), measured = xy(in.veh.vel);
    const double gain = cfg.pos_gain, brake_z = kBrakeShare * lim.max_accel_z;
    uint32_t by = 0;
    const int n = barriers(in, space, cfg);
    // Towards ground that rises it does not go on where it must not climb any more.
    if (in.veh.agl < kTooLow * lim.min_agl && in.veh.pos.z < kTouch - lim.max_alt_above_home && task.known <= 0)
        v = std::max(1 - lim.max_accel * dt / std::max(norm(v_), 1e-6), 0.0) * v_;
    v = closest_allowed(v, barrier_, n, lim.max_speed_xy, by);
    held_ = (by & DR_LIM_OBSTACLE) != 0;
    flags |= by;

    // Never faster than the vehicle can see.  To get out of a limit, above all out of the way of the person, the margin around obstacles
    // may be used up: at the speed that is asked for by those limits which this way serves.
    // A nod comes on top: it brakes by itself before the vehicle would for something new.
    double most = std::max({sight(v, up, in, space.map, cfg, t, space.radius), task.known, norm(v_) - lim.max_accel * dt}) +
                  std::max(dot(sway_, v) / std::max(norm(v), 1e-6), 0.0);
    double push = 0, blind = 0;
    for (int i = 0; i < n; ++i) {
        if (barrier_[i].group == kFence || !(dot(barrier_[i].a, v) < 0)) continue;
        push = std::max(push, barrier_[i].asks);
        if (barrier_[i].group == kOffInner) blind = std::max(blind, std::min(barrier_[i].asks, kBackBlind));
    }
    if (push > 0) most = std::max({most, blind, std::min(push, sight(v, up, in, space.map, cfg, t, cfg.vehicle_radius + kTouch, true))});
    if (norm(v) > most) { v = (most / norm(v)) * v; flags |= DR_LIM_OBSTACLE; }
    if (cfg.careful && up < 0 && task.known <= 0) {     // straight down it goes slowly, also when only the sideways part of its way is held back
        const double sink = std::max(sinking(v, up, v, in, task, space, cfg, t), -up_ - lim.max_accel_z * dt);
        if (up < -sink) { up = -sink; flags |= DR_LIM_CAREFUL_SINK; }
    }

    // Vertical, from the least to the most important limit; the last one wins.
    if (tracked && task.move == Task::kStation && !task.station->shot.hold_position) {
        const double low = -in.vel.z - braking_speed(in.feet() - in.veh.pos.z - lim.min_height, gain, brake_z);
        if (up < low) { up = low; flags |= DR_LIM_HEIGHT; }
    }
    if (const double low = -approach(task.floor - in.veh.pos.z, in.veh.vel.z, gain, brake_z, true); up < low) { up = low; flags |= DR_LIM_HEIGHT; }
    // The highest level allowed rises with the person.  It does not push the vehicle down.
    const double lifts = tracked ? std::max(-in.vel.z, 0.0) : 0.0;
    const double highest = std::max(lifts + approach(in.veh.pos.z - space.top, -in.veh.vel.z - lifts, gain, brake_z, true), 0.0);
    if (up > highest) { flags |= up > highest + kNoticed ? top_flags(cfg) : 0; up = highest; }
    double roof = kFar, floor = -kFar;
    space.each([&](const Obstacle& o) {
        const Vec2 to = xy(o.pos) - pos;
        const double far = norm(to), above = in.veh.pos.z - o.pos.z, apart = std::fabs(above), reach = space.radius + o.radius;
        // Beside the vehicle: left to the horizontal limits, unless it is too late to stop before it.  Then the vehicle flies
        // over it or under it, and must not get any closer in height.
        const bool passes = dot(to, measured) > far * std::max(stopping_speed(far - cfg.vehicle_radius - kTouch, cfg.obstacle_brake, kVehicleLag), kDrifting);
        if (apart < reach && far >= std::min(apart, kCore * reach) && !passes) return;
        if (apart >= reach && far >= kCore * reach) {
            // Diagonally above or below: harmless as long as one of the two motions can still be stopped.
            const Vec2 a = (1 / far) * to;
            if (dot(a, v) <= std::max(beside(far - reach, dot(a, measured), cfg), 0.0)) return;
        }
        double s = towards(apart - reach, above > 0 ? -in.veh.vel.z : in.veh.vel.z, gain, brake_z);
        // The higher and the lower parts of a wall that it stands beside are no reason to go down or up.
        if (far > cfg.vehicle_radius + kTouch && dot(to, measured) <= far * kDrifting) s = std::max(s, 0.0);
        if (above > 0) roof = std::min(roof, s);
        else floor = std::max(floor, -s);
    });
    const double ceiling = approach(lim.max_alt_above_home + in.veh.pos.z, -in.veh.vel.z, gain, brake_z, tracked);
    if (up > ceiling) { up = ceiling; flags |= DR_LIM_CEILING; }
    if (up > roof) { up = roof; flags |= DR_LIM_OBSTACLE; }
    if (up < floor) {
        up = floor;
        flags |= DR_LIM_OBSTACLE;
        if (floor > -0.1) off_ = off_flat_;  // this is as low as it gets
    }
    double low = floor;
    if (const double below = in.below(); std::isfinite(below)) {
        const double rise = clamp(in.terrain_rate, 0.0, norm(measured));    // steeper than 45 deg is no slope but the edge of a car or a hedge
        const double lift = approach(in.veh.pos.z - space.top + kLift * lim.min_agl, -in.veh.vel.z, gain, brake_z, false);
        const double ground = std::min(rise - approach(below - lim.min_agl, rise + in.veh.vel.z, gain, brake_z, tracked), lift);
        if (up < ground) { up = ground; flags |= DR_LIM_GROUND; }
        low = std::max(low, ground);
    }
    // Squeezed: stay in the middle.  But what only forbids it to come closer is not pushed out of the way.
    if (low > roof) up = low > floor || (floor > 0 && roof < 0) ? 0.5 * (low + roof) : 0.0;
    // Something behind it, or that it cannot see there, may keep it from getting out of the way of somebody who walks at it.  Then it does
    // not come down on them either, for nothing but the legal ceiling.  And nothing lifts it through that one.
    uint32_t beside = in.expected() && norm(pos - xy(in.pos)) < circle(in, away_from(in), lim) ? DR_LIM_MIN_DISTANCE : 0;
    for (int i = 0; i < in.other_count; ++i)
        if (const Bystander& p = in.others[i]; norm(pos - p.pos) < circle(p, away_from(in, p.pos), lim)) beside |= DR_LIM_BYSTANDER;
    if (up < 0 && beside) { up = std::max(up, std::min(ceiling, 0.0)); flags |= beside; }
    up = std::min(up, std::max(ceiling, 0.0));
    if (up > lim.max_speed_up || up < -lim.max_speed_down) flags |= DR_LIM_SPEED;
    up = clamp(up, -lim.max_speed_down, lim.max_speed_up);
}

void Planner::aim(const PlanInput& in, const Task& task, const dr_config& cfg, double dt, dr_command& cmd) {
    const dr_limits& lim = cfg.limits;
    const bool aiming = task.look != Task::kPerson || in.expected() || (in.status == DR_TRACK_LOST && task.keep_looking);
    if (!in.have_vehicle || !in.have_camera) {
        cmd.cam_elevation = cam_ref_ + cam_trim_;
        return;
    }
    // Without a target the cradle stays where it is.  Somebody else may turn it as long as the vehicle does not fly.
    const bool idle = !aiming && !cmd.valid;
    if (!cam_ready_ || (cam_idle_ && !idle)) { cam_ref_ = cam_lag_ = in.cam.el; cam_ready_ = true; }
    cam_idle_ = idle;

    const Vec3 body = in.pos - Vec3{0, 0, 0.5 * in.body_height} - in.veh.pos;
    if (aiming) {
        Aim want{task.az, task.el};
        double turn = task.az_rate, tilt = 0, sweep = 0, off = kPi / 2;
        if (task.look != Task::kToward) {
            const Vec3 to = task.look == Task::kAt ? task.at - in.veh.pos : body;
            const double flat = std::max(std::hypot(to.x, to.y), 0.5), range = norm(to);
            off = std::atan2(std::hypot(to.x, to.y), std::fabs(to.z));
            // Half way between the measured and the commanded velocity is what the vehicle does when the yaw responds.
            const Vec3 moving = task.look == Task::kAt ? Vec3{0, 0, 0} : in.vel, rate = moving - (cmd.valid ? 0.5 * (in.veh.vel + cmd.vel) : in.veh.vel);
            turn = (to.x * rate.y - to.y * rate.x) / (flat * flat);
            tilt = (to.z * (to.x * rate.x + to.y * rate.y) / flat - rate.z * flat) / std::max(range * range, 0.25);
            const bool framed = task.look == Task::kPerson && task.station;
            want = aim_for(std::atan2(to.y, to.x), elevation_of(to), framed ? task.station->shot.frame_x : 0, framed ? task.station->shot.frame_y : 0);
        }
        // The bearing to somebody (nearly) right below has no meaning: the vehicle would turn to and fro after every step and
        // every error of their place.  There the yaw stands still as long as they are seen.  When they drop out of the
        // picture they may be on any side: it turns all the way round until it sees them.
        below_ = off < (below_ ? kAside : kOverhead);
        if (below_ && task.look == Task::kPerson && in.status != DR_TRACK_TRACKING) {
            if (sweep_t_ == 0) sweep_sign_ = sign(wrap(want.az - in.cam.az));
            sweep_t_ += dt;
            sweep = sweep_sign_ * kRoundRate;
        } else if (task.look == Task::kPerson && in.status == DR_TRACK_SEARCHING) {  // triangle wave around the last bearing, first the way the subject went
            if (sweep_t_ == 0) sweep_sign_ = sign(turn);
            sweep_t_ += dt;
            const double phase = std::fmod(sweep_t_ * kSweepRate / kSweepAngle + 1, 4.0);
            want.az = wrap(want.az + sweep_sign_ * kSweepAngle * (phase < 2 ? phase - 1 : 3 - phase));
            sweep = sweep_sign_ * (phase < 2 ? kSweepRate : -kSweepRate);
        } else {
            sweep_t_ = 0;
        }
        cmd.yaw_rate = below_ ? sweep : cfg.yaw_gain * steady_turn(wrap(want.az - in.cam.az), yaw_dir_) + (sweep != 0 ? sweep : turn);
        if (std::fabs(cmd.yaw_rate) > lim.max_yaw_rate) {
            cmd.yaw_rate = sign(cmd.yaw_rate) * lim.max_yaw_rate;
            cmd.limit_flags |= DR_LIM_YAW_RATE;
        }
        cmd.cam_rate = clamp(cfg.cam_gain * (want.el - cam_ref_) + tilt, -lim.max_cam_rate, lim.max_cam_rate);
        cam_ref_ = clamp(cam_ref_ + cmd.cam_rate * dt, -kPi / 2, kPi / 2);
    }
    if (in.expected()) {
        const double z = dot(in.cam.f, body), x = dot(in.cam.r, body), y = dot(in.cam.d, body);
        const bool ahead = z > 0.05 * norm(body);
        cmd.pred_xn = ahead ? clamp(x / z, -5, 5) : 5 * sign(x);
        cmd.pred_yn = ahead ? clamp(y / z, -5, 5) : 5 * sign(y);
    }

    // The cradle has no position feedback.  Its error shows as the difference to the phone's own elevation.
    cam_lag_ += (cam_ref_ - cam_lag_) * std::min(1.0, dt / kCradleLag);
    const auto stop = [&](double el, double& limited) {
        const double tilt = cradle_tilt(in.veh.roll, in.veh.pitch, el);
        const double ok = clamp(tilt, lim.cam_elevation_min, lim.cam_elevation_max);
        if (ok == tilt) { limited = el; return false; }
        limited = cradle_elevation(in.veh.roll, in.veh.pitch, ok);
        return true;
    };
    if (stop(cam_ref_ + cam_trim_, cmd.cam_elevation)) cmd.limit_flags |= DR_LIM_CAM_RANGE;
    else if (!idle) cam_trim_ = clamp(cam_trim_ + kTrimGain * (cam_lag_ - in.cam.el) * dt, -kTrimMax, kTrimMax);
}

dr_command Planner::step(const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    const dr_limits& lim = cfg.limits;
    dr_command cmd{};
    cmd.t = t;
    const bool goal_taken = route_.goal_taken;
    route_ = Route{};
    route_.direct = true;
    off_ = off_flat_ = kFar;
    const Vec2 lean = lean_acceleration(in.veh);
    lay_ = lay_ + std::min(dt / kGlanceTime, 1.0) * ((1 / kGravity) * lean - lay_);
    if (in.have_vehicle && in.veh.armed && map.alive(3, t) && t - glance_t_ > kGlanceTime - 0.5 * dt) {
        glance_[glances_++ % kGlances] = {t, in.veh.pos, lay_};
        glance_t_ = t;
    }

    if (in.flying()) {
        cmd.valid = 1;
        const Vec2 measured = xy(in.veh.vel);
        if (!flying_) {  // take over at the speed the vehicle has
            v_ = norm(measured) > lim.max_speed_xy ? (lim.max_speed_xy / norm(measured)) * measured : measured;
            up_ = clamp(-in.veh.vel.z, -lim.max_speed_down, lim.max_speed_up);
            lean_ = thrust_ = lean;     // it hovered until now, so this is the wind
            slow_ = measured;
            dip_ = (1 / kGravity) * lean;
            pinned_ = kept_ = nod_ = vain_ = 0;
            navigator_.reset();
            flying_ = true;
        }
        const double w = std::min(dt / kWindTime, 1.0), w_push = std::min(dt / kPushTime, 1.0), w_dip = std::min(dt / kDipTime, 1.0);
        const Vec2 push = (1 / kPushTime) * (measured - slow_);     // its own acceleration takes a part of the lean, the wind the rest
        slow_ = slow_ + w_push * (measured - slow_);
        thrust_ = thrust_ + w_push * (lean - thrust_);
        const Vec2 change = thrust_ - push - lean_;
        lean_ = lean_ + w * change;
        lean_var_ += w * ((1 - w) * dot(change, change) - lean_var_);
        dip_ = dip_ + w_dip * ((1 / kGravity) * lean - dip_);

        const Space space{map, cfg.vehicle_radius + cfg.obstacle_margin, in.tracked(), in.pos, in.body_height,
                          in.expected() ? 1.1 * lim.min_distance : 0.0, lim.max_radius_from_home, in.top(lim),
                          worst_sigma(in.pos_var[0], in.pos_var[1], in.pos_var[2])};
        double fastest = std::max(in.speed_share * lim.max_speed_xy, std::min(1.0, lim.max_speed_xy));
        Wish wish{};
        bool moving = false;
        // Somebody out of sight is mostly behind a trunk or a corner.  The shot goes on around the place where they should be,
        // which soon brings them into view again.
        if (task.move == Task::kStation && in.expected() && !task.station->shot.hold_position) {
            if (task.speed > 0) fastest = std::min(fastest, task.speed + norm(xy(in.vel)));
            wish = follow(in, task, space, cfg, t, dt, fastest, goal_taken, cmd.limit_flags);
            moving = true;
        } else if (task.move == Task::kPoint) {
            if (task.speed > 0) fastest = std::min(fastest, task.speed);
            wish = {xy(task.velocity), -task.velocity.z, task.goal, task.via};
            const double k = std::min({1.0, fastest / std::max(norm(wish.v), 1e-6), (wish.up > 0 ? lim.max_speed_up : lim.max_speed_down) / std::max(std::fabs(wish.up), 1e-6)});
            wish.v = k * wish.v, wish.up *= k;
            moving = true;
        }
        if (task.fresh) navigator_.reset();
        if (task.replan) navigator_.replan();
        if (moving) go_round(in, task, space, cfg, t, dt, fastest, wish);
        else navigator_.reset();
        if (route_.blocked && route_.low) cmd.limit_flags |= top_flags(cfg);
        const Vec2 hope = wish.v;
        const double hoped = norm(hope);
        uint32_t bent = 0;
        if (cfg.careful && moving) {        // where a limit bends the way, it is that way which the sensors have to look at
            const int n = barriers(in, space, cfg);
            wish.v = closest_allowed(hope, barrier_, n, lim.max_speed_xy, bent);
            if (std::min(hoped, norm(wish.v)) > kBlind) route_.aside = std::atan2(hope.x * wish.v.y - hope.y * wish.v.x, dot(hope, wish.v));
        }
        const Wish asked = wish;
        // While it needs nods it does not go down on the spot.  So where it has to, and is nearly above its place, there are none.
        const bool over = moving && route_.direct && asked.up < -kInPlace &&
                          (task.move == Task::kStation ? off_flat_ < kOver * task.station->distance && norm(xy(in.vel)) < kHover : norm(xy(task.goal) - xy(in.veh.pos)) < kOverPoint);
        const bool sinks = moving && asked.up < -kInPlace;
        resting_ = sinks && (resting_ ? vain_ > 0 : vain_ > kVain);
        nod(moving && !over && !resting_ ? asked.v : Vec2{}, asked.up, in, task, map, cfg, t, dt);
        double most = std::max(sight(wish.v, wish.up, in, map, cfg, t, space.radius), task.known);
        const bool round = task.move == Task::kStation && route_.direct;
        Vec2 towards = asked.v;
        if (round && nod_ <= 0 && most < kBlind && norm(asked.v) > kInPlace) {
            // Nothing sees the way to its place around the person, and a nod would not help: closer to them first, where the camera looks.
            const double aside = wrap(std::atan2(asked.v.y, asked.v.x) - in.cam.az), az = in.cam.az + sign(aside) * kLookAside;
            const Vec2 inward = norm(asked.v) * std::cos(std::fabs(aside) - kLookAside) * Vec2{std::cos(az), std::sin(az)};
            const double other = std::fabs(aside) > kLookAside && std::fabs(aside) < kPi / 2 ? sight(inward, wish.up, in, map, cfg, t, space.radius) : 0.0;
            if (other > most) wish.v = towards = inward, most = other;
        }
        if (norm(wish.v) > most) {
            wish.v = (most / norm(wish.v)) * wish.v;
            cmd.limit_flags |= DR_LIM_OBSTACLE;
            if (most < kBlind && norm(asked.v) > kInPlace) {
                navigator_.wait(dt);
                // At the right distance on the wrong side of the person it is held as well, but that is no reason to give up.
                const Vec2 away = xy(in.veh.pos) - xy(in.pos);
                route_.blind = !round || std::fabs(dot(asked.v, away)) > kInPlace * norm(away);
            }
        }
        if (bent && norm(wish.v - std::min(1.0, most / std::max(hoped, 1e-6)) * hope) > 0.1) cmd.limit_flags |= bent;     // at that speed as well
        if (cfg.careful && wish.up < 0 && task.known <= 0) {
            const double sink = sinking(towards, asked.up, v_, in, task, space, cfg, t);
            if (wish.up < -sink) { wish.up = -sink; cmd.limit_flags |= DR_LIM_CAREFUL_SINK; }
        }

        // Smoothing and slew limit first, then the safety limits, which may override both.
        const double share = std::min(dt / kSmooth, 1.0);
        const Vec2 dv = share * (wish.v - v_);
        Vec2 v = v_ + dv;
        double up = up_ + share * (wish.up - up_);
        const double step_xy = lim.max_accel * dt, step_z = lim.max_accel_z * dt;
        if (norm(dv) > step_xy) { v = v_ + (step_xy / norm(dv)) * dv; cmd.limit_flags |= DR_LIM_ACCEL; }
        if (std::fabs(up - up_) > step_z) { up = up_ + sign(up - up_) * step_z; cmd.limit_flags |= DR_LIM_ACCEL; }
        const Vec2 steady = v;
        sway_ = nod_ > 0 ? ((nod_high_ ? 1 : -1) * kNodTime / (2 * kPi * follow_) * std::sin(2 * kPi * nod_ / kNodTime)) * nod_push_ : Vec2{};
        if (nod_ > 0) { v = v + sway_; cmd.limit_flags |= DR_LIM_NOD; }
        keep_clear(in, task, space, cfg, t, dt, v, up, cmd.limit_flags);
        // Whoever stands in the way will go on: that is no reason to look for another one.
        kept_ = moving && (cmd.limit_flags & DR_LIM_BYSTANDER) && hoped > kInPlace && norm(v) < 0.25 * hoped ? kept_ + dt : 0;
        if (kept_ > 0) navigator_.wait(dt);
        v_ = nod_ > 0 ? v - sway_ : v;
        if (nod_ > 0 && norm(v_) > norm(steady)) v_ = steady;     // what a limit takes from a nod is not made up for
        pinned_ = moving && (held_ || (bent & DR_LIM_OBSTACLE)) && hoped > kInPlace && norm(v_) < 0.25 * std::min(hoped, most) ? pinned_ + dt : 0;
        if (norm(xy(in.veh.pos) - vain_at_) > kVainWay) vain_at_ = xy(in.veh.pos), vain_ = 0;
        vain_ = sinks ? std::max(vain_ + (nod_ > 0 ? dt : -dt), 0.0) : 0.0;
        up_ = up;
        cmd.vel = {v.x, v.y, -up};
    } else {
        flying_ = false;
    }
    aim(in, task, cfg, dt, cmd);
    if (!cmd.valid) cmd.yaw_rate = 0;
    return cmd;
}

}  // namespace dragon
