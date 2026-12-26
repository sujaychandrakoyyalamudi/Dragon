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
constexpr double kEps = 1e-9;

Vec2 xy(Vec3 v) { return {v.x, v.y}; }

// Horizontal acceleration that the thrust of a leaning vehicle in level flight gives.
Vec2 lean_acceleration(const dr_vehicle_state& s) {
    const double cr = std::cos(s.roll), sr = std::sin(s.roll), cp = std::cos(s.pitch), sp = std::sin(s.pitch);
    const double forward = -cr * sp, right = sr, up = std::max(cr * cp, 0.2);
    return (kGravity / up) * Vec2{forward * std::cos(s.yaw) - right * std::sin(s.yaw), forward * std::sin(s.yaw) + right * std::cos(s.yaw)};
}

}  // namespace

Vec2 closest_allowed(Vec2 wanted, Barrier* c, int n, double vmax, uint32_t& flags) {
    // Corners of the allowed set: where two boundaries (lines or the speed circle) of the first m barriers meet.
    Vec2 corner[16];
    const auto corners = [&](int m) {
        int k = 0;
        for (int i = 0; i < m; ++i) {
            const Vec2 along{-c[i].a.y, c[i].a.x};
            const double half = vmax * vmax - c[i].b * c[i].b;
            if (half >= 0)
                for (double s : {-std::sqrt(half), std::sqrt(half)}) corner[k++] = c[i].b * c[i].a + s * along;
            for (int j = 0; j < i; ++j) {
                const double det = c[i].a.x * c[j].a.y - c[i].a.y * c[j].a.x;
                if (std::fabs(det) > 1e-9)
                    corner[k++] = {(c[i].b * c[j].a.y - c[j].b * c[i].a.y) / det, (c[i].a.x * c[j].b - c[j].a.x * c[i].b) / det};
            }
        }
        return k;
    };
    const auto allowed = [&](Vec2 v, int m) {
        if (norm(v) > vmax * (1 + kEps) + kEps) return false;
        for (int i = 0; i < m; ++i)
            if (dot(c[i].a, v) > c[i].b + kEps * (1 + std::fabs(c[i].b))) return false;
        return true;
    };
    n = std::min(n, 3);
    for (int i = 0; i < n; ++i) {  // relax what is impossible, most important barrier first
        double least = allowed(-vmax * c[i].a, i) ? -vmax : 1e300;
        for (int k = corners(i) - 1; k >= 0; --k)
            if (allowed(corner[k], i)) least = std::min(least, dot(c[i].a, corner[k]));
        if (least < 1e299 && c[i].b < least) c[i].b = least;
    }
    Vec2 best{0, 0};
    double cost = 1e300;
    const auto consider = [&](Vec2 v) {
        if (allowed(v, n) && dot(v - wanted, v - wanted) < cost) { best = v; cost = dot(v - wanted, v - wanted); }
    };
    consider(wanted);
    if (norm(wanted) > vmax) consider((vmax / norm(wanted)) * wanted);
    for (int i = 0; i < n; ++i) consider(wanted - (dot(c[i].a, wanted) - c[i].b) * c[i].a);
    for (int k = corners(n) - 1; k >= 0; --k) consider(corner[k]);
    if (norm(best - wanted) > 1e-9)
        for (int i = 0; i < n; ++i)
            if (dot(c[i].a, best) > c[i].b - 1e-6) flags |= c[i].flag;
    return best;
}

// Velocity that holds or approaches the station around the subject.
void Planner::follow(const PlanInput& in, const dr_config& cfg, double t, double dt, Vec2& v, double& up, uint32_t& flags) {
    const dr_limits& lim = cfg.limits;
    const Vec2 rel = xy(in.veh.pos) - xy(in.pos), vs = xy(in.vel);
    const double d = norm(rel), h = in.pos.z - in.veh.pos.z;
    const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
    const Vec2 side{-out.y, out.x};
    const double bearing = std::atan2(out.y, out.x);
    const double brake = kBrakeShare * lim.max_accel, brake_z = kBrakeShare * lim.max_accel_z;

    if (!resolved_) {
        distance_ = std::isfinite(shot_.distance) ? shot_.distance : d;
        height_ = std::isfinite(shot_.height) ? shot_.height : h;
        azimuth_ = shot_.azimuth;
        resolved_ = true;
    }
    if (shot_.azimuth_ref == DR_AZ_COURSE && !std::isfinite(azimuth_) && in.course_valid) azimuth_ = wrap(bearing - in.course);
    if (shot_.azimuth_ref == DR_AZ_WORLD && !std::isfinite(azimuth_)) azimuth_ = bearing;

    double turn = 0;  // angle still to go around the subject
    if (std::isfinite(azimuth_) && (shot_.azimuth_ref == DR_AZ_WORLD || (shot_.azimuth_ref == DR_AZ_COURSE && in.course_valid)))
        turn = steady_turn(wrap(azimuth_ + (shot_.azimuth_ref == DR_AZ_COURSE ? in.course : 0) - bearing), turn_dir_);

    // An orbit cannot be flown faster than the vehicle can turn its velocity vector.
    const double side_max = std::min(std::sqrt(brake * std::max(d, 1.0)), lim.max_speed_xy);
    const double d_min = kStationMargin * lim.min_distance, d_max = lim.max_distance;
    double rd = shot_.distance_rate, rh = shot_.height_rate;
    double ra = clamp(shot_.azimuth_rate, -side_max / std::max(d, 1.0), side_max / std::max(d, 1.0));
    const bool active = t >= shot_t_ && (shot_.duration <= 0 || clock_ < shot_.duration);
    // Wait for a vehicle that falls more than two seconds behind the moving station.
    const auto late = [](double error, double rate) { return rate != 0 && error * sign(rate) > 1.0 + 2 * std::fabs(rate); };
    const bool behind = late(distance_ - d, rd) || late(height_ - h, rh) || late(d * turn, d * ra);
    if (active && !behind) {
        clock_ += dt;
        distance_ += rd * dt;
        height_ += rh * dt;
        azimuth_ = wrap(azimuth_ + ra * dt);  // NaN stays NaN
    } else {
        rd = rh = ra = 0;
    }
    if (distance_ <= d_min) { flags |= distance_ < d_min ? DR_LIM_MIN_DISTANCE : 0; distance_ = d_min; rd = std::max(rd, 0.0); }
    if (distance_ >= d_max) { flags |= distance_ > d_max ? DR_LIM_MAX_DISTANCE : 0; distance_ = d_max; rd = std::min(rd, 0.0); }
    if (height_ <= lim.min_height) { flags |= height_ < lim.min_height ? DR_LIM_HEIGHT : 0; height_ = lim.min_height; rh = std::max(rh, 0.0); }
    if (height_ >= lim.max_height) { flags |= height_ > lim.max_height ? DR_LIM_HEIGHT : 0; height_ = lim.max_height; rh = std::min(rh, 0.0); }

    if (shot_.azimuth_ref == DR_AZ_FREE) ra = 0;
    const double v_side = clamp(braking_speed(d * turn, cfg.pos_gain, brake) + d * ra, -side_max, side_max);
    // Behind a moving subject the vehicle needs room to stop when the subject does, like a car behind another one.
    // Upwind of the subject it needs room for gusts it cannot resist, which push it closer.
    const double closing = std::max(-dot(out, vs), 0.0), against = norm(lean_);
    const double load = (against + 2 * std::sqrt(lean_var_)) / (kGravity * std::tan(lim.max_tilt));
    const double upwind = clamp((load - kGustFrom) / (1 - kGustFrom), 0, 1) * std::max(dot(out, lean_), 0.0) / std::max(against, 0.1);
    const double room = kReaction * closing + sq(closing) / (2 * lim.max_accel) + kGustRoom * lim.min_distance * upwind;
    const double wanted = std::min(std::max(distance_, lim.min_distance + room), d_max);
    if (wanted > distance_) flags |= DR_LIM_MIN_DISTANCE;
    // The vehicle's velocity lags; on an arc that would carry it outwards.
    const double v_out = braking_speed(wanted - d, cfg.pos_gain, brake) + rd - kVehicleLag * sq(v_side) / std::max(d, 1.0);
    up = -cfg.vel_feedforward * in.vel.z + braking_speed(height_ - h, cfg.pos_gain, brake_z) + rh;

    // Matching the subject's speed comes first, corrections get what is left of the speed limit.
    Vec2 ff = cfg.vel_feedforward * vs;
    const Vec2 fix = v_out * out + v_side * side;
    if (norm(ff) > lim.max_speed_xy) ff = (lim.max_speed_xy / norm(ff)) * ff;
    double share = 1;
    if (norm(ff + fix) > lim.max_speed_xy) {
        const double a = dot(fix, fix), b = dot(ff, fix), c = dot(ff, ff) - sq(lim.max_speed_xy);
        share = clamp((-b + std::sqrt(std::max(b * b - a * c, 0.0))) / a, 0, 1);
        flags |= DR_LIM_SPEED;
    }
    v = ff + share * fix;

    // Largest distance and height are framing limits, not safety limits: they stay subject to the slew limit.
    const double drift = dot(out, v - vs) - braking_speed(d_max - d, cfg.pos_gain, brake);
    if (drift > 0) { v = v - drift * out; flags |= DR_LIM_MAX_DISTANCE; }
    const double top = -in.vel.z + braking_speed(lim.max_height - h, cfg.pos_gain, brake_z);
    if (up > top) { up = top; flags |= DR_LIM_HEIGHT; }
}

void Planner::aim(const PlanInput& in, const dr_config& cfg, double dt, dr_command& cmd) {
    const dr_limits& lim = cfg.limits;
    const bool visible = in.status == DR_TRACK_TRACKING || in.status == DR_TRACK_COASTING || in.status == DR_TRACK_SEARCHING;
    if (!in.have_vehicle || !in.have_camera) {
        cmd.cam_elevation = cam_ref_ + cam_trim_;
        return;
    }
    // Without a subject the cradle stays where it is; on the ground it may still be turned by hand.
    if (!cam_ready_ || (!visible && !cmd.valid)) { cam_ref_ = cam_lag_ = in.cam.el; cam_ready_ = true; }

    if (visible) {
        const Vec3 to = in.pos - Vec3{0, 0, 0.5 * in.body_height} - in.veh.pos;
        const double flat = std::max(std::hypot(to.x, to.y), 0.5), range = norm(to);
        // Half way between the measured and the commanded velocity is what the vehicle does when the yaw responds.
        const Vec3 rate = in.vel - (cmd.valid ? 0.5 * (in.veh.vel + cmd.vel) : in.veh.vel);
        const double turn = (to.x * rate.y - to.y * rate.x) / (flat * flat);
        const double tilt = (to.z * (to.x * rate.x + to.y * rate.y) / flat - rate.z * flat) / std::max(range * range, 0.25);
        Aim want = aim_for(std::atan2(to.y, to.x), elevation_of(to), shot_.frame_x, shot_.frame_y);
        double sweep = 0;
        if (in.status == DR_TRACK_SEARCHING) {  // triangle wave around the last bearing, first the way the subject went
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

        const double z = dot(in.cam.f, to), x = dot(in.cam.r, to), y = dot(in.cam.d, to);
        cmd.pred_xn = z > 0.05 * range ? clamp(x / z, -5, 5) : 5 * sign(x);
        cmd.pred_yn = z > 0.05 * range ? clamp(y / z, -5, 5) : 5 * sign(y);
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

dr_command Planner::step(const PlanInput& in, const dr_config& cfg, double t, double dt) {
    const dr_limits& lim = cfg.limits;
    dr_command cmd{};
    cmd.t = t;
    const bool tracked = in.status == DR_TRACK_TRACKING || in.status == DR_TRACK_COASTING;

    if (in.have_vehicle && in.veh.armed && in.veh.guided) {
        cmd.valid = 1;
        const Vec2 pos = xy(in.veh.pos), measured = xy(in.veh.vel);
        if (!flying_) {  // take over at the speed the vehicle has
            v_ = norm(measured) > lim.max_speed_xy ? (lim.max_speed_xy / norm(measured)) * measured : measured;
            up_ = clamp(-in.veh.vel.z, -lim.max_speed_down, lim.max_speed_up);
            flying_ = true;
        }
        const Vec2 change = lean_acceleration(in.veh) - lean_;
        const double w = std::min(dt / kWindTime, 1.0);
        lean_ = lean_ + w * change;
        lean_var_ += w * ((1 - w) * dot(change, change) - lean_var_);
        Vec2 v{0, 0};
        double up = 0;
        if (tracked && !shot_.hold_position) follow(in, cfg, t, dt, v, up, cmd.limit_flags);

        // Smoothing and slew limit first, then the safety barriers, which may override both.
        const double share = std::min(dt / kSmooth, 1.0);
        const Vec2 dv = share * (v - v_);
        v = v_ + dv;
        up = up_ + share * (up - up_);
        const double step_xy = lim.max_accel * dt, step_z = lim.max_accel_z * dt;
        if (norm(dv) > step_xy) { v = v_ + (step_xy / norm(dv)) * dv; cmd.limit_flags |= DR_LIM_ACCEL; }
        if (std::fabs(up - up_) > step_z) { up = up_ + sign(up - up_) * step_z; cmd.limit_flags |= DR_LIM_ACCEL; }

        const double gain = cfg.pos_gain, brake = kBrakeShare * lim.max_accel, brake_z = kBrakeShare * lim.max_accel_z;
        // Speed at which a limit may be approached.  The vehicle answers late, so the way it flies until then is taken off
        // the room that is left.  Without a subject the vehicle only has to stop: the fixed limits never push it.
        const auto approach = [&](double room, double closing, double accel, bool push) {
            const double s = braking_speed(room - kVehicleLag * std::max(closing, 0.0), gain, accel);
            return push ? s : std::max(s, 0.0);
        };
        Barrier b[2];
        int n = 0;
        if (tracked) {
            const Vec2 rel = pos - xy(in.pos);
            const double d = norm(rel);
            const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
            const double var = sq(out.x) * in.pos_var[0] + 2 * out.x * out.y * in.pos_var[1] + sq(out.y) * in.pos_var[2];
            const double keep_out = lim.min_distance + std::min(std::sqrt(std::max(var, 0.0)), 0.1 * lim.min_distance);
            const double away = dot(out, xy(in.vel));
            b[n++] = {-1.0 * out, approach(d - keep_out, away - dot(out, measured), brake, true) - away, DR_LIM_MIN_DISTANCE};
        }
        const double r = norm(pos);
        if (r > 0.1) b[n++] = {(1 / r) * pos, approach(lim.max_radius_from_home - r, dot(pos, measured) / r, brake, tracked), DR_LIM_GEOFENCE};
        v = closest_allowed(v, b, n, lim.max_speed_xy, cmd.limit_flags);

        // Vertical limits from the least to the most important; the last one wins.
        if (tracked && !shot_.hold_position) {
            const double low = -in.vel.z - braking_speed(in.pos.z - in.veh.pos.z - lim.min_height, gain, brake_z);
            if (up < low) { up = low; cmd.limit_flags |= DR_LIM_HEIGHT; }
        }
        const double ceiling = approach(lim.max_alt_above_home + in.veh.pos.z, -in.veh.vel.z, brake_z, tracked);
        if (up > ceiling) { up = ceiling; cmd.limit_flags |= DR_LIM_CEILING; }
        if (std::isfinite(in.veh.agl)) {
            const double rise = std::max(in.terrain_rate, 0.0);
            const double floor = rise - approach(in.veh.agl - lim.min_agl, rise + in.veh.vel.z, brake_z, tracked);
            if (up < floor) { up = floor; cmd.limit_flags |= DR_LIM_GROUND; }
        }
        if (up > lim.max_speed_up || up < -lim.max_speed_down) cmd.limit_flags |= DR_LIM_SPEED;
        up = clamp(up, -lim.max_speed_down, lim.max_speed_up);

        v_ = v;
        up_ = up;
        cmd.vel = {v.x, v.y, -up};
    } else {
        flying_ = false;
    }
    if (!in.have_vehicle) cmd.valid = 0;
    aim(in, cfg, dt, cmd);
    if (!cmd.valid) cmd.yaw_rate = 0;
    return cmd;
}

}  // namespace dragon
