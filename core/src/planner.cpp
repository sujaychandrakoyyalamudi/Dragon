#include "planner.hpp"

namespace dragon {
namespace {

constexpr double kStationMargin = 1.15;    // stations stay this factor outside min_distance
constexpr double kBrakeShare = 0.6;        // share of max_accel planned for braking and for flying a circle
constexpr double kVehicleLag = 0.4;        // s, velocity response of the vehicle (ArduCopter SITL, both sizes)
constexpr double kReaction = 1.5;          // s from the moment a person stops until the vehicle brakes
constexpr double kSmooth = 0.4;            // s, time constant of the velocity command
constexpr double kWindTime = 6.0;          // s, average of the lean that resists the wind
constexpr double kGustFrom = 0.6;          // share of the lean limit in use from which on upwind of the subject is risky
constexpr double kGustRoom = 2.0;          // extra distance there at full use of the lean limit, in min_distance
constexpr double kSweepAngle = deg(30), kSweepRate = deg(20);
constexpr double kTrimGain = 0.5, kTrimMax = 0.15, kCradleLag = 0.2;
constexpr double kGravity = 9.81;

constexpr double kChord = deg(50);         // part of an arc around the subject that counts as a straight way
constexpr double kCornerCut = 0.3;         // m off a corner of the way
constexpr double kBackOut = 0.5;           // m/s, away from something that is too close
constexpr double kObstacleGain = 1.5;      // 1/s, room to an obstacle -> speed; critically damped with kVehicleLag
constexpr double kTouch = 0.3;             // m between the propellers and an obstacle when all margin is used up
constexpr double kRiseReact = 0.55;        // s until a climb slows down
constexpr double kBlind = 0.2;             // m/s, holding rather than flying
constexpr double kCore = 0.75;             // share of the clearance that things above and below have to keep to the side, so that a wall
                                           // alongside does not stop a climb; more than 1 / sqrt(2): diagonally the full clearance stays
constexpr double kDipTime = 1.0;           // s, average of the vehicle's attitude for the scan plane

Vec2 xy(Vec3 v) { return {v.x, v.y}; }

// Horizontal acceleration that the thrust of a leaning vehicle in level flight gives.
Vec2 lean_acceleration(const dr_vehicle_state& s) {
    const double cr = std::cos(s.roll), sr = std::sin(s.roll), cp = std::cos(s.pitch), sp = std::sin(s.pitch);
    const double forward = -cr * sp, right = sr, up = std::max(cr * cp, 0.2);
    return (kGravity / up) * Vec2{forward * std::cos(s.yaw) - right * std::sin(s.yaw), forward * std::sin(s.yaw) + right * std::cos(s.yaw)};
}

// Closest velocity to `wanted` in the speed disc that keeps the first n barriers, those from `from` on relaxed by
// `slack`.  False if there is none.  Takes in the most violated barrier until all are kept: the closest velocity lies on
// its boundary then.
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
            if (k > 60) return true;
        }
        used[k++] = i;
    }
    return true;
}

}  // namespace

Vec2 closest_allowed(Vec2 wanted, Barrier* c, int n, double vmax, uint32_t& flags) {
    Vec2 v{0, 0};
    for (int from = 0, to = 0; from < n; from = to) {
        double least = 0;
        for (; to < n && c[to].group == c[from].group; ++to) least = std::min(least, c[to].b);
        if (closest(wanted, c, to, from, 0, vmax, v)) continue;
        double lo = 0, hi = vmax - least;
        for (int i = 0; i < 40; ++i) {
            const double mid = 0.5 * (lo + hi);
            (closest(wanted, c, to, from, mid, vmax, v) ? hi : lo) = mid;
        }
        for (int i = from; i < to; ++i) c[i].b += hi;
    }
    closest(wanted, c, n, n, 0, vmax, v);
    if (norm(v - wanted) > 1e-9)
        for (int i = 0; i < n; ++i)
            if (dot(c[i].a, v) > c[i].b - 1e-6) flags |= c[i].flag;
    return v;
}

double stopping_speed(double room, double accel, double react) {
    return room > 0 ? accel * (std::sqrt(react * react + 2 * room / accel) - react) : 0.0;
}

double corner_speed(double bend, double far, double accel) { return std::sqrt(2 * accel * (kCornerCut / std::max(bend * bend, 1e-4) + far)); }

// Velocity that holds or approaches the station around the subject.
Planner::Wish Planner::follow(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, double fastest,
                              bool goal_taken, uint32_t& flags) {
    const dr_limits& lim = cfg.limits;
    Station& s = *task.station;
    const dr_shot& shot = s.shot;
    const Vec2 rel = xy(in.veh.pos) - xy(in.pos), vs = xy(in.vel);
    const double d = norm(rel), h = in.pos.z - in.veh.pos.z;
    const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
    const Vec2 side{-out.y, out.x};
    const double bearing = std::atan2(out.y, out.x);
    const double brake = kBrakeShare * lim.max_accel, brake_z = kBrakeShare * lim.max_accel_z;

    if (!s.resolved) {
        s.distance = std::isfinite(shot.distance) ? shot.distance : d;
        s.height = std::isfinite(shot.height) ? shot.height : h;
        s.azimuth = shot.azimuth;
        s.resolved = true;
    }
    if (shot.azimuth_ref == DR_AZ_COURSE && !std::isfinite(s.azimuth) && in.course_valid) s.azimuth = wrap(bearing - in.course);
    if (shot.azimuth_ref == DR_AZ_WORLD && !std::isfinite(s.azimuth)) s.azimuth = bearing;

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
    const bool behind = !goal_taken && (late(s.distance - d, rd) || late(s.height - h, rh) || late(d * turn, d * ra));
    if (active && !behind) {
        s.clock += dt;
        s.distance += rd * dt;
        s.height += rh * dt;
        s.azimuth = wrap(s.azimuth + ra * dt);  // NaN stays NaN
    } else {
        rd = rh = ra = 0;
    }
    if (s.distance <= d_min) { flags |= s.distance < d_min ? DR_LIM_MIN_DISTANCE : 0; s.distance = d_min; rd = std::max(rd, 0.0); }
    if (s.distance >= d_max) { flags |= s.distance > d_max ? DR_LIM_MAX_DISTANCE : 0; s.distance = d_max; rd = std::min(rd, 0.0); }
    if (s.height <= lim.min_height) { flags |= s.height < lim.min_height ? DR_LIM_HEIGHT : 0; s.height = lim.min_height; rh = std::max(rh, 0.0); }
    if (s.height >= lim.max_height) { flags |= s.height > lim.max_height ? DR_LIM_HEIGHT : 0; s.height = lim.max_height; rh = std::min(rh, 0.0); }

    if (shot.azimuth_ref == DR_AZ_FREE) ra = 0;
    // Behind a moving subject the vehicle needs room to stop when the subject does, like a car behind another one.
    // Upwind of the subject it needs room for gusts it cannot resist, which push it closer.
    const double closing = std::max(-dot(out, vs), 0.0), against = norm(lean_);
    const double load = (against + 2 * std::sqrt(lean_var_)) / (kGravity * std::tan(lim.max_tilt));
    const double upwind = clamp((load - kGustFrom) / (1 - kGustFrom), 0, 1) * std::max(dot(out, lean_), 0.0) / std::max(against, 0.1);
    const double room = kReaction * closing + sq(closing) / (2 * lim.max_accel) + kGustRoom * lim.min_distance * upwind;
    double wanted = std::min(std::max(s.distance, lim.min_distance + room), d_max);
    if (wanted > s.distance) flags |= DR_LIM_MIN_DISTANCE;
    const auto around = [&](double angle, double far) { return xy(in.pos) + far * Vec2{std::cos(bearing + angle), std::sin(bearing + angle)}; };
    const double seen = std::max(space.in_view(around(turn, 1) - xy(in.pos), wanted, in.veh.pos.z), d_min);
    if (seen < wanted) { wanted = seen; flags |= DR_LIM_OBSTACLE; }
    const double v_side = clamp(braking_speed(std::min(d, wanted) * turn, cfg.pos_gain, brake) + d * ra, -side_max, side_max);
    // The vehicle's velocity lags; on an arc that would carry it outwards.
    const double v_out = braking_speed(wanted - d, cfg.pos_gain, brake) + rd - kVehicleLag * sq(v_side) / std::max(d, 1.0);

    Wish w{};
    w.up = -cfg.vel_feedforward * in.vel.z + braking_speed(s.height - h, cfg.pos_gain, brake_z) + rh;
    const Vec2 goal = around(turn, wanted);
    w.goal = {goal.x, goal.y, in.pos.z - s.height};
    w.via = std::fabs(turn) > kChord ? around(sign(turn) * kChord, d) : goal;
    off_ = std::hypot(std::hypot(wanted - d, d * turn), s.height - h);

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
    if (route_.blocked) w.up = 0;
    const Vec2 to = route_.next - xy(in.veh.pos);
    const double far = norm(to);
    double speed = std::min(fastest, braking_speed(route_.length, cfg.pos_gain, brake) + moving);
    if (route_.length > far + 0.5) speed = std::min(speed, corner_speed(route_.bend, far, brake));
    w.v = far > 0.05 ? (speed / far) * to : Vec2{0, 0};
}

// Largest speed in the direction of v that lets the vehicle stop within the reach of the sensors that look there, with
// `stop_short` m to spare; 0 when none of them sees that far.
double Planner::sight(Vec2 v, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short) const {
    if (cfg.sense_range <= 0 || !map.armed() || norm(v) < 1e-6) return kFar;
    const Vec2 u = (1 / norm(v)) * v;
    double reach = map.alive(0, t) ? cfg.sense_range : 0;
    if (map.alive(1, t) && in.have_camera && dot(u, xy(in.cam.f)) >= std::cos(cfg.depth_half_fov)) reach = std::max(reach, cfg.depth_range);
    if (map.alive(3, t)) {
        // The scanner sees one plane, fixed to the airframe.  It counts as far as this plane stays in the layer that has
        // to be free, and above the ground.
        const double dip = dip_[0] * u.x + dip_[1] * u.y;
        double room = cfg.vehicle_radius + cfg.obstacle_margin;
        if (dip > 0 && std::isfinite(in.veh.agl)) room = std::min(room, std::max(in.veh.agl - cfg.obstacle_ground, 0.0));
        reach = std::max(reach, std::min(cfg.scan_range, room / std::max(std::fabs(dip), 1e-3)));
    }
    return stopping_speed(reach - stop_short, cfg.obstacle_brake, cfg.obstacle_react);
}

// Applies all safety limits.  They may override the slew limit.
void Planner::keep_clear(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, Vec2& v, double& up,
                         uint32_t& flags) {
    const dr_limits& lim = cfg.limits;
    const bool tracked = in.tracked();
    const Vec2 pos = xy(in.veh.pos), measured = xy(in.veh.vel);
    const double gain = cfg.pos_gain, brake = kBrakeShare * lim.max_accel, brake_z = kBrakeShare * lim.max_accel_z;
    // Speed at which a limit may be approached.  The vehicle answers late, so the way it flies until then is taken off
    // the room that is left.  Without a subject the vehicle only has to stop: the fixed limits never push it.
    const auto approach = [&](double room, double closing, double accel, bool push) {
        const double s = braking_speed(room - kVehicleLag * std::max(closing, 0.0), gain, accel);
        return push ? s : std::max(s, 0.0);
    };
    const auto towards = [&](double room, double closing, double k, double accel) {
        room -= kVehicleLag * std::max(closing, 0.0);
        return room < 0 ? -std::min(kBackOut, -room) : braking_speed(room, k, accel);
    };
    // Obstacles beside the vehicle: the same, and never faster than the speed cap for something first seen at that distance.
    const auto beside = [&](double room, double closing) {
        const double most = room > 0 ? stopping_speed(room, cfg.obstacle_brake, cfg.obstacle_react) : kFar;
        return std::min(towards(room, closing, kObstacleGain, cfg.obstacle_brake), most);
    };

    // Horizontal.  Not getting closer to an obstacle comes first, then the keep-out radius of the subject, then getting
    // away from an obstacle, then the geofence.
    int n = 0;
    double push = 0;  // largest speed that a limit asks for
    const auto obstacles = [&](bool back_out) {
        space.each([&](const Obstacle& o) {
            const Vec2 to = xy(o.pos) - pos;
            const double far = norm(to), apart = std::fabs(o.pos.z - in.veh.pos.z), r = space.radius + o.radius;
            if (apart >= r || far < apart || far < 0.05) return;
            const Vec2 a = (1 / far) * to;
            const double b = beside(far - r, dot(a, measured));
            if (back_out ? b < 0 : b < lim.max_speed_xy) barrier_[n++] = {a, back_out ? b : std::max(b, 0.0), DR_LIM_OBSTACLE, back_out ? 2 : 0};
            if (back_out) push = std::max(push, -b);
        });
    };
    obstacles(false);
    if (space.keep_out > 0) {
        const Vec2 rel = pos - xy(in.pos);
        const double d = norm(rel);
        const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
        const double var = sq(out.x) * in.pos_var[0] + 2 * out.x * out.y * in.pos_var[1] + sq(out.y) * in.pos_var[2];
        const double keep_out = lim.min_distance + std::min(std::sqrt(std::max(var, 0.0)), 0.1 * lim.min_distance);
        const double away = dot(out, xy(in.vel));
        double need = away - approach(d - keep_out, away - dot(out, measured), brake, true);
        if (!tracked) need = std::min(need, 0.0);  // it does not give way to somebody who may not be there
        barrier_[n++] = {-1.0 * out, -need, DR_LIM_MIN_DISTANCE, 1};
        push = std::max(push, need);
    }
    obstacles(true);
    const double r = norm(pos);
    if (r > 0.1) barrier_[n++] = {(1 / r) * pos, approach(lim.max_radius_from_home - r, dot(pos, measured) / r, brake, tracked), DR_LIM_GEOFENCE, 3};
    v = closest_allowed(v, barrier_, n, lim.max_speed_xy, flags);

    // Never faster than the vehicle can see.  To get out of a limit the margin around obstacles may be used up.
    double most = std::max(sight(v, in, space.map, cfg, t, space.radius), norm(v_) - lim.max_accel * dt);
    if (push > 0) most = std::max(most, std::min(push, sight(v, in, space.map, cfg, t, cfg.vehicle_radius + kTouch)));
    if (norm(v) > most) { v = (most / norm(v)) * v; flags |= DR_LIM_OBSTACLE; }

    // Vertical, from the least to the most important limit; the last one wins.
    if (tracked && task.move == Task::kStation && !task.station->shot.hold_position) {
        const double low = -in.vel.z - braking_speed(in.pos.z - in.veh.pos.z - lim.min_height, gain, brake_z);
        if (up < low) { up = low; flags |= DR_LIM_HEIGHT; }
    }
    double roof = kFar, floor = -kFar;
    space.each([&](const Obstacle& o) {
        const Vec2 to = xy(o.pos) - pos;
        const double far = norm(to), above = in.veh.pos.z - o.pos.z, apart = std::fabs(above), reach = space.radius + o.radius;
        if (apart < reach && far >= apart) return;  // beside the vehicle
        if (far >= kCore * reach) {
            // Diagonally above or below: harmless as long as one of the two motions can still be stopped.
            if (apart < reach) return;
            const Vec2 a = (1 / far) * to;
            if (dot(a, v) <= std::max(beside(far - reach, dot(a, measured)), 0.0)) return;
        }
        const double s = towards(apart - reach, above > 0 ? -in.veh.vel.z : in.veh.vel.z, gain, brake_z);
        if (above > 0) roof = std::min(roof, s);
        else floor = std::max(floor, -s);
    });
    const double ceiling = approach(lim.max_alt_above_home + in.veh.pos.z, -in.veh.vel.z, brake_z, tracked);
    if (up > ceiling) { up = ceiling; flags |= DR_LIM_CEILING; }
    if (up > roof) { up = roof; flags |= DR_LIM_OBSTACLE; }
    if (up < floor) { up = floor; flags |= DR_LIM_OBSTACLE; }
    if (std::isfinite(in.veh.agl)) {
        const double rise = std::max(in.terrain_rate, 0.0);
        const double ground = rise - approach(in.veh.agl - lim.min_agl, rise + in.veh.vel.z, brake_z, tracked);
        if (up < ground) { up = ground; flags |= DR_LIM_GROUND; }
        floor = std::max(floor, ground);
    }
    if (floor > roof) up = 0.5 * (floor + roof);  // squeezed: stay in the middle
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
    // Without a target the cradle stays where it is; on the ground it may still be turned by hand.
    if (!cam_ready_ || (!aiming && !cmd.valid)) { cam_ref_ = cam_lag_ = in.cam.el; cam_ready_ = true; }

    const Vec3 body = in.pos - Vec3{0, 0, 0.5 * in.body_height} - in.veh.pos;
    if (aiming) {
        Aim want{task.az, task.el};
        double turn = task.az_rate, tilt = 0, sweep = 0;
        if (task.look != Task::kToward) {
            const Vec3 to = task.look == Task::kAt ? task.at - in.veh.pos : body;
            const double flat = std::max(std::hypot(to.x, to.y), 0.5), range = norm(to);
            // Half way between the measured and the commanded velocity is what the vehicle does when the yaw responds.
            const Vec3 moving = task.look == Task::kAt ? Vec3{0, 0, 0} : in.vel, rate = moving - (cmd.valid ? 0.5 * (in.veh.vel + cmd.vel) : in.veh.vel);
            turn = (to.x * rate.y - to.y * rate.x) / (flat * flat);
            tilt = (to.z * (to.x * rate.x + to.y * rate.y) / flat - rate.z * flat) / std::max(range * range, 0.25);
            const bool framed = task.look == Task::kPerson && task.station;
            want = aim_for(std::atan2(to.y, to.x), elevation_of(to), framed ? task.station->shot.frame_x : 0, framed ? task.station->shot.frame_y : 0);
        }
        if (task.look == Task::kPerson && in.status == DR_TRACK_SEARCHING) {  // triangle wave around the last bearing, first the way the subject went
            if (sweep_t_ == 0) sweep_sign_ = sign(turn);
            sweep_t_ += dt;
            const double phase = std::fmod(sweep_t_ * kSweepRate / kSweepAngle + 1, 4.0);
            want.az = wrap(want.az + sweep_sign_ * kSweepAngle * (phase < 2 ? phase - 1 : 3 - phase));
            sweep = sweep_sign_ * (phase < 2 ? kSweepRate : -kSweepRate);
        } else {
            sweep_t_ = 0;
        }
        cmd.yaw_rate = cfg.yaw_gain * steady_turn(wrap(want.az - in.cam.az), yaw_dir_) + (sweep != 0 ? sweep : turn);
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
        const double a = std::sin(in.veh.pitch), b = std::cos(in.veh.pitch) * std::cos(in.veh.roll);
        limited = std::asin(clamp(std::hypot(a, b) * std::sin(ok + std::atan2(a, b)), -1, 1));
        return true;
    };
    if (stop(cam_ref_ + cam_trim_, cmd.cam_elevation)) cmd.limit_flags |= DR_LIM_CAM_RANGE;
    else cam_trim_ = clamp(cam_trim_ + kTrimGain * (cam_lag_ - in.cam.el) * dt, -kTrimMax, kTrimMax);
}

dr_command Planner::step(const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt) {
    const dr_limits& lim = cfg.limits;
    dr_command cmd{};
    cmd.t = t;
    const bool goal_taken = route_.goal_taken;
    route_ = Route{};
    route_.direct = true;
    off_ = kFar;

    if (in.flying()) {
        cmd.valid = 1;
        const Vec2 measured = xy(in.veh.vel);
        const Vec2 lean = lean_acceleration(in.veh);
        if (!flying_) {  // take over at the speed the vehicle has
            v_ = norm(measured) > lim.max_speed_xy ? (lim.max_speed_xy / norm(measured)) * measured : measured;
            up_ = clamp(-in.veh.vel.z, -lim.max_speed_down, lim.max_speed_up);
            dip_[0] = lean.x / kGravity, dip_[1] = lean.y / kGravity;
            pinned_ = 0;
            navigator_.reset();
            flying_ = true;
        }
        const Vec2 change = lean - lean_;
        const double w = std::min(dt / kWindTime, 1.0), w_dip = std::min(dt / kDipTime, 1.0);
        lean_ = lean_ + w * change;
        lean_var_ += w * ((1 - w) * dot(change, change) - lean_var_);
        dip_[0] += w_dip * (lean.x / kGravity - dip_[0]);
        dip_[1] += w_dip * (lean.y / kGravity - dip_[1]);

        // Without a subject the ground below takes the place of their feet.
        const double feet = in.status != DR_TRACK_IDLE ? in.pos.z : std::isfinite(in.veh.agl) ? in.veh.pos.z + in.veh.agl : -kFar;
        const Space space{map, cfg.vehicle_radius + cfg.obstacle_margin, in.tracked(), in.pos, in.body_height,
                          in.expected() ? 1.1 * lim.min_distance : 0.0, lim.max_radius_from_home, std::max(-lim.max_alt_above_home, feet - lim.max_height)};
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
        if (moving) go_round(in, task, space, cfg, t, dt, fastest, wish);
        else navigator_.reset();
        const double most = sight(wish.v, in, map, cfg, t, space.radius);
        if (norm(wish.v) > most) {
            wish.v = (most / norm(wish.v)) * wish.v;
            cmd.limit_flags |= DR_LIM_OBSTACLE;
            route_.blind = most < kBlind;
            if (route_.blind) navigator_.wait(dt);
        }
        if (cfg.sense_range > 0 && map.armed()) {
            const double reach = map.alive(0, t) ? cfg.sense_range : 0;
            const double rise = stopping_speed(reach - cfg.vehicle_radius - kTouch, 0.8 * lim.max_accel_z, kRiseReact);
            if (wish.up > rise) { wish.up = rise; cmd.limit_flags |= DR_LIM_OBSTACLE; }
        }

        // Smoothing and slew limit first, then the safety limits, which may override both.
        const double share = std::min(dt / kSmooth, 1.0);
        const Vec2 dv = share * (wish.v - v_);
        Vec2 v = v_ + dv;
        double up = up_ + share * (wish.up - up_);
        const double step_xy = lim.max_accel * dt, step_z = lim.max_accel_z * dt;
        if (norm(dv) > step_xy) { v = v_ + (step_xy / norm(dv)) * dv; cmd.limit_flags |= DR_LIM_ACCEL; }
        if (std::fabs(up - up_) > step_z) { up = up_ + sign(up - up_) * step_z; cmd.limit_flags |= DR_LIM_ACCEL; }
        keep_clear(in, task, space, cfg, t, dt, v, up, cmd.limit_flags);
        pinned_ = moving && norm(wish.v) > 0.3 && norm(v) < 0.25 * norm(wish.v) && (cmd.limit_flags & DR_LIM_OBSTACLE) ? pinned_ + dt : 0;

        v_ = v;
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
