// C ABI: input checks, time keeping and defaults around the tracker, the mission and the planner.
#include "dragon_core.h"

#include <limits>
#include <new>

#include "mission.hpp"
#include "tracker.hpp"

using namespace dragon;

struct dr_core {
    dr_config cfg{};
    History history;
    Tracker tracker;
    ObstacleMap map;
    Mission mission;
    Planner planner;
    dr_subject subject{};
    double now = 0;        // time of the last step
    double odd = kNever;   // time of a step after it that was not believed
    double elevation = 0;  // last command to the cradle
    bool stepped = false;

    static constexpr double kNever = -1e18, kFarOff = 5.0;
    // Samples far from the time of the last step are glitches.
    bool plausible(double t) const { return sane(t, 1e12) && (!stepped || (t >= now - kFarOff && t <= now + kAhead)); }
    double latest() const { return stepped ? now + kUsual : kFar; }      // of a sample whose time is beyond doubt
    static constexpr double kUsual = 0.1;        // s, twice the time between two steps
};

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kNear = 20, kUnsure = 0.015;  // m, and m per m farther away that the height of their feet counts less (0.9 deg of error)

bool sane(const dr_vec3& v, double limit) { return dragon::sane(v.x, limit) && dragon::sane(v.y, limit) && dragon::sane(v.z, limit); }

// Replaces fields that are missing, non-finite or out of any sensible range by the defaults.
dr_config checked(const dr_config* in) {
    const dr_config def = dr_default_config();
    if (!in) return def;
    dr_config c = *in;
    const auto fix = [](double& v, double lo, double hi, double fallback) { if (!(v >= lo && v <= hi)) v = fallback; };
    fix(c.subject_height, 0.5, 2.5, def.subject_height);
    fix(c.subject_height_sigma, 0.005, 0.5, def.subject_height_sigma);
    fix(c.subject_accel_sigma, 0.05, 20, def.subject_accel_sigma);
    fix(c.bearing_sigma, 1e-4, 0.2, def.bearing_sigma);
    fix(c.size_sigma_rel, 0.005, 0.5, def.size_sigma_rel);
    fix(c.gate_sigma, 1, 20, def.gate_sigma);
    fix(c.appearance_min, 0, 1, def.appearance_min);
    fix(c.coast_time, kTrackingTime, 30, def.coast_time);
    fix(c.lost_time, c.coast_time, 600, std::max(def.lost_time, c.coast_time));
    fix(c.pos_gain, 0.05, 5, def.pos_gain);
    fix(c.vel_feedforward, 0, 1, def.vel_feedforward);
    fix(c.yaw_gain, 0.05, 10, def.yaw_gain);
    fix(c.cam_gain, 0.1, 50, def.cam_gain);
    fix(c.course_min_speed, 0.05, 10, def.course_min_speed);
    dr_limits& l = c.limits;
    const dr_limits& d = def.limits;
    fix(l.min_distance, 0.5, 200, d.min_distance);
    fix(l.max_distance, 1.3 * l.min_distance, 500, std::max(d.max_distance, 1.3 * l.min_distance));
    fix(l.min_height, -50, 120, d.min_height);
    fix(l.max_height, l.min_height, 200, std::max(d.max_height, l.min_height));
    fix(l.max_alt_above_home, 0, 1000, d.max_alt_above_home);
    fix(l.max_radius_from_home, 1, 10000, d.max_radius_from_home);
    fix(l.max_speed_xy, 0.1, 40, d.max_speed_xy);
    fix(l.max_speed_up, 0.1, 20, d.max_speed_up);
    fix(l.max_speed_down, 0.1, 20, d.max_speed_down);
    fix(l.min_agl, 0, 100, d.min_agl);
    fix(l.max_accel, 0.1, 30, d.max_accel);
    fix(l.max_accel_z, 0.1, 30, d.max_accel_z);
    fix(l.max_yaw_rate, 0.05, 10, d.max_yaw_rate);
    fix(l.cam_elevation_min, -kPi, kPi, d.cam_elevation_min);
    fix(l.cam_elevation_max, l.cam_elevation_min, kPi, std::max(d.cam_elevation_max, l.cam_elevation_min));
    fix(l.max_cam_rate, 0.05, 20, d.max_cam_rate);
    fix(l.max_tilt, 0.1, 1.4, d.max_tilt);
    fix(c.vehicle_radius, 0.02, 2, def.vehicle_radius);
    fix(c.obstacle_margin, 0, 20, def.obstacle_margin);
    fix(c.obstacle_radius, 0, 5, def.obstacle_radius);
    fix(c.obstacle_self_radius, 0, 5, def.obstacle_self_radius);
    fix(c.obstacle_memory, 0, 600, def.obstacle_memory);
    fix(c.obstacle_brake, 0.1, 20, def.obstacle_brake);
    fix(c.obstacle_ground, 0, 20, def.obstacle_ground);
    fix(c.sense_range, 0, 200, def.sense_range);
    fix(c.depth_range, 0, 200, def.depth_range);
    fix(c.depth_half_fov, 0, kPi / 2, def.depth_half_fov);
    fix(c.return_distance, 1.15 * l.min_distance, 200, std::max(def.return_distance, 1.15 * l.min_distance));
    fix(c.return_height, l.min_height, l.max_height, clamp(def.return_height, l.min_height, l.max_height));
    fix(c.return_speed, 0.1, 40, def.return_speed);
    fix(c.search_time, 0, 600, def.search_time);
    fix(c.stuck_time, 0.5, 120, def.stuck_time);
    fix(c.scan_range, 0, 200, def.scan_range);
    fix(c.obstacle_react, 0, 5, def.obstacle_react);
    fix(c.careful_ceiling, 0, 1000, def.careful_ceiling);
    fix(c.scan_height, 0, 2, def.scan_height);
    fix(c.scan_lean, 0, 0.2, def.scan_lean);
    if (c.careful) {
        l.max_height = std::min(l.max_height, std::max(c.careful_ceiling, l.min_height));
        c.return_height = std::min(c.return_height, l.max_height);
    }
    return c;
}

// NED z of the ground below the vehicle; NaN if unknown.
double ground_z(const dr_core& c, double t) {
    dr_vehicle_state s;
    return !c.history.vehicle_at(t, kMaxExtrapolation, s) ? kNaN : std::isfinite(s.agl) ? s.pos.z + s.agl : c.history.ground();
}

void publish(dr_core& c, const Track& k, int status, double t) {
    dr_subject& s = c.subject;
    s = dr_subject{};
    s.t = t;
    s.status = status;
    if (status == DR_TRACK_IDLE) return;
    s.pos = k.pos();
    s.vel = k.vel();
    s.pos_sigma = worst_sigma(k.P[0][0], k.P[0][1], k.P[1][1]);
    if (c.history.has_vehicle())
        s.range = norm(s.pos - Vec3{0, 0, 0.5 * c.tracker.body_height(k)} - c.history.newest_vehicle().pos);
    s.course = c.tracker.course();
    s.time_since_seen = std::max(0.0, t - k.last_seen);
}

bool finite(const dr_command& m) {
    const double v[] = {m.vel.x, m.vel.y, m.vel.z, m.yaw_rate, m.cam_elevation, m.cam_rate, m.pred_xn, m.pred_yn};
    for (double x : v)
        if (!std::isfinite(x)) return false;
    return true;
}

}  // namespace

uint32_t dr_abi_version(void) { return DR_CORE_ABI_VERSION; }

uint32_t dr_abi_struct_size(int32_t n) {
    static constexpr uint32_t size[] = {sizeof(dr_vec3), sizeof(dr_vehicle_state), sizeof(dr_camera_attitude), sizeof(dr_detection),
                                        sizeof(dr_shot), sizeof(dr_limits), sizeof(dr_config), sizeof(dr_subject), sizeof(dr_command),
                                        sizeof(dr_obstacle), sizeof(dr_plan_item), sizeof(dr_mission_status)};
    return n >= 0 && n < static_cast<int32_t>(sizeof size / sizeof size[0]) ? size[n] : 0;
}

dr_config dr_default_config(void) { return dr_vehicle_config(DR_VEHICLE_S); }

dr_config dr_vehicle_config(int32_t vehicle) {
    const bool large = vehicle == DR_VEHICLE_L;
    dr_config c{};
    c.subject_height = 1.75;
    c.subject_height_sigma = 0.06;
    c.subject_accel_sigma = 1.5;
    c.bearing_sigma = 0.012;
    c.size_sigma_rel = 0.08;
    c.gate_sigma = 4.0;
    c.appearance_min = 0.25;
    c.coast_time = 2.0;
    c.lost_time = 12.0;
    c.pos_gain = 0.7;
    c.vel_feedforward = 1.0;
    c.yaw_gain = 2.0;
    c.cam_gain = 5.0;
    c.course_min_speed = 0.6;
    dr_limits& l = c.limits;
    l.min_distance = large ? 7.0 : 3.0;
    l.max_distance = large ? 60.0 : 12.0;
    l.min_height = large ? 2.0 : 1.0;
    l.max_height = large ? 60.0 : 8.0;
    l.max_alt_above_home = large ? 105.0 : 55.0;  // the flight controller's fences: 110 and 60
    l.max_radius_from_home = large ? 140.0 : 50.0;
    l.max_speed_xy = large ? 12.0 : 4.0;
    l.max_speed_up = large ? 3.0 : 2.0;
    l.max_speed_down = large ? 1.5 : 1.2;
    l.min_agl = large ? 2.0 : 1.0;
    l.max_accel = large ? 2.5 : 2.0;
    l.max_accel_z = 1.0;
    l.max_yaw_rate = large ? 1.2 : 1.6;
    l.cam_elevation_min = deg(-70);
    l.cam_elevation_max = deg(50);
    l.max_cam_rate = 1.5;
    l.max_tilt = deg(large ? 55 : 35);            // both 25 in first flights, as set in the flight controller
    c.vehicle_radius = large ? 0.27 : 0.20;
    c.obstacle_margin = large ? 2.03 : 1.10;
    c.obstacle_radius = 0.1;
    c.obstacle_self_radius = large ? 0.35 : 0.28;
    c.obstacle_memory = 15.0;
    c.obstacle_brake = large ? 4.0 : 1.9;
    c.obstacle_ground = large ? 1.0 : 0.5;
    c.sense_range = 0;                            // an option; 0.3 by day, 0.8 in dim light
    c.depth_range = 4.0;
    c.depth_half_fov = deg(25);                   // of 27 up and down, 36 to the sides
    c.return_distance = large ? 9.0 : 5.0;
    c.return_height = large ? 4.0 : 2.0;
    c.return_speed = large ? 6.0 : 2.5;
    c.search_time = 25.0;
    c.stuck_time = 4.0;
    c.scan_range = 6.0;                           // by day; 10 in dim light
    c.obstacle_react = large ? 0.95 : 0.55;
    c.careful = 1;
    c.careful_ceiling = large ? 5.0 : 3.0;        // take-offs go up to 5.0 and 2.5
    c.scan_height = 0.22;                         // of both
    c.scan_lean = deg(2);
    return c;
}

dr_core* dr_core_create(const dr_config* cfg) {
    dr_core* c = new (std::nothrow) dr_core;
    if (c) dr_core_set_config(c, cfg);
    return c;
}

void dr_core_destroy(dr_core* c) { delete c; }

void dr_core_set_config(dr_core* c, const dr_config* cfg) {
    if (!c) return;
    c->cfg = checked(cfg);
    c->tracker.configure(c->cfg);
}

void dr_core_set_vehicle(dr_core* c, const dr_vehicle_state* in) {
    if (!c || !in || !c->plausible(in->t) || !sane(in->pos, 1e6) || !sane(in->vel, 200)) return;
    if (!dragon::sane(in->roll, 10) || !dragon::sane(in->pitch, 10) || !dragon::sane(in->yaw, 1e3)) return;
    const dr_vehicle_state& s = *in;
    Vec3 pivot, shift;
    double turn = 0;
    if (c->history.absorb_reset(s, pivot, shift, turn)) {
        c->tracker.rebase(pivot, shift, turn);
        c->map.rebase(pivot, shift, turn);
        c->mission.rebase(pivot, shift, turn);
        c->planner.rebase();
    }
    c->history.add_vehicle(s, c->tracker.locked() ? c->tracker.level() : kNaN, c->latest());
}

void dr_core_set_camera(dr_core* c, const dr_camera_attitude* in) {
    if (!c || !in || !c->plausible(in->t) || !dragon::sane(in->elevation, 10) || !dragon::sane(in->roll, 10)) return;
    dr_camera_attitude a = *in;
    if (!dragon::sane(a.yaw, 1e3)) a.yaw = kNaN;
    c->history.add_camera(a, c->latest());
}

int32_t dr_core_lock(dr_core* c, double t, const dr_detection* det, int32_t count, int32_t index) {
    if (!c) return -1;
    if (index < 0) {
        c->tracker.release();
        publish(*c, Track{}, DR_TRACK_IDLE, c->now);
        return -1;
    }
    CameraPose cam;
    if (!det || index >= count || !c->plausible(t) || !c->history.pose_at(t, kMaxExtrapolation, cam)) return -1;
    const int32_t locked = c->tracker.lock(t, cam, ground_z(*c, t), det, count, index);
    if (locked < 0) return -1;
    c->mission.new_subject();
    publish(*c, c->tracker.predicted(t), DR_TRACK_TRACKING, t);
    return locked;
}

int32_t dr_core_frame(dr_core* c, double t, const dr_detection* det, int32_t count) {
    CameraPose cam;
    if (!c || !c->plausible(t) || !c->history.pose_at(t, kMaxExtrapolation, cam)) return -1;
    return c->tracker.frame(t, cam, ground_z(*c, t), det, det ? std::max(count, 0) : 0);
}

void dr_core_set_shot(dr_core* c, double t, const dr_shot* in) {
    if (!c || !in || !dragon::sane(t, 1e12)) return;
    dr_shot s = *in;
    if (s.azimuth_ref < DR_AZ_WORLD || s.azimuth_ref > DR_AZ_FREE) s.azimuth_ref = DR_AZ_FREE;
    for (double* v : {&s.distance, &s.height, &s.azimuth})
        if (!dragon::sane(*v, 1e4)) *v = kNaN;  // keep the current value
    for (double* v : {&s.distance_rate, &s.height_rate, &s.azimuth_rate, &s.duration})
        if (!dragon::sane(*v, 1e4)) *v = 0;
    for (double* v : {&s.frame_x, &s.frame_y})
        if (!dragon::sane(*v, 1.5)) *v = 0;
    c->mission.set_shot(t, s);
}

dr_command dr_core_step(dr_core* c, double t) {
    dr_command none{};
    if (!c) return none;
    none.t = c->now;
    none.mode = c->mission.mode();
    none.cam_elevation = c->elevation;
    if (!dragon::sane(t, 1e12)) return none;
    // The time of a step far from the last one is wrong, unless the next one goes on from there.
    if (c->stepped && (t < c->now - 1.0 || t > c->now + kAhead) && !(t > c->odd && t < c->odd + dr_core::kFarOff)) {
        c->odd = t;
        return none;
    }
    c->odd = dr_core::kNever;
    if (c->stepped && t < c->now - 1.0) {  // the caller restarted its clock: nothing stored is valid any more
        c->history.clear();
        c->tracker.forget();
        c->map.clear();
        c->mission.new_clock();
        c->planner.new_clock();
        c->stepped = false;
    }
    double dt = c->stepped ? std::max(t - c->now, 0.0) : 0.0;
    if (dt > 0.5) c->planner.disengage();  // the autopilot has stopped on its own by now
    dt = std::min(dt, 0.2);
    c->now = c->stepped ? std::max(c->now, t) : t;
    c->stepped = true;
    t = c->now;

    PlanInput in{};
    in.status = c->tracker.update_status(t);
    in.have_vehicle = c->history.vehicle_at(t, 0.5, in.veh);
    in.terrain_rate = in.have_vehicle ? c->history.terrain_rate() : 0.0;
    in.reading = c->history.below();
    in.last_ground = c->history.ground();
    in.have_camera = c->history.pose_at(t, 0.5, in.cam);
    if (!in.have_camera) in.cam.az = in.veh.yaw;
    const Track k = c->tracker.predicted(t);
    c->tracker.update_course(k, in.status == DR_TRACK_TRACKING, dt);
    in.pos = k.pos();
    in.vel = k.vel();
    const double climb = Tracker::kSlope * std::hypot(in.vel.x, in.vel.y);
    in.vel.z = clamp(in.vel.z, -climb, climb);      // they only climb when they walk
    in.stands_at = c->tracker.level();
    in.level = in.stands_at + kUnsure * std::max(std::hypot(in.pos.x - in.veh.pos.x, in.pos.y - in.veh.pos.y) - kNear, 0.0);
    in.body_height = c->tracker.body_height(k);
    in.pos_var[0] = k.P[0][0];
    in.pos_var[1] = k.P[0][1];
    in.pos_var[2] = k.P[1][1];
    in.course = c->tracker.course();
    in.course_valid = c->tracker.course_valid();
    Bystander others[kMaxOthers];
    in.others = others;
    in.other_count = c->tracker.bystanders(t, others);

    if (in.have_vehicle && !in.veh.armed) c->map.flown.clear();  // another flight may begin somewhere else
    else if (in.have_vehicle) c->map.flown.visit(in.veh.pos, 2.5 * c->cfg.vehicle_radius, c->mission.returning());
    // What the vehicle has flown over is out of view when it comes down on the other side.
    // Somebody who walks by is soon forgotten.  But a hedge, too, is in view for a moment only when it takes a nod to see it.
    const double brief = c->cfg.careful ? Planner::kLooked + 0.5 : 3.0, memory = c->cfg.careful ? std::max(c->cfg.obstacle_memory, brief) : c->cfg.obstacle_memory;
    c->map.forget(t, c->planner.above() ? std::max(memory, 60.0) : memory, brief);
    const Task task = c->mission.begin(in, c->map, c->cfg, t, dt);
    dr_command cmd = c->planner.step(in, task, c->map, c->cfg, t, dt);
    c->mission.finish(in, c->planner, c->map, c->cfg, dt, cmd);
    if (c->history.doubt_begins()) cmd.events |= DR_EVT_RANGEFINDER;
    c->tracker.look_for_lost(c->mission.returning());
    publish(*c, k, in.status, t);
    if (finite(cmd)) {
        c->elevation = cmd.cam_elevation;
        return cmd;
    }
    none.t = t;
    none.mode = cmd.mode;
    none.events = cmd.events;
    return none;
}

dr_subject dr_core_subject(const dr_core* c) { return c ? c->subject : dr_subject{}; }

void dr_core_obstacles(dr_core* c, int32_t source, int32_t frame, double t, const dr_obstacle* points, int32_t count) {
    if (!c || source < 0 || source >= DR_OBS_SOURCES || frame < DR_FRAME_NED || frame > DR_FRAME_CAMERA || !c->plausible(t)) return;
    dr_vehicle_state veh;
    CameraPose cam;
    if (!c->history.vehicle_at(t, kMaxExtrapolation, veh)) return;
    if (frame == DR_FRAME_CAMERA && !c->history.pose_at(t, kMaxExtrapolation, cam)) return;
    c->map.heard(source, c->stepped ? std::min(t, c->now) : t);

    const Track k = c->tracker.predicted(t);
    const int status = c->tracker.update_status(t);
    const bool person = status == DR_TRACK_TRACKING || status == DR_TRACK_COASTING;
    const Space space{c->map, 0, person, k.pos(), c->tracker.body_height(k), 0, 0, 0, worst_sigma(k.P[0][0], k.P[0][1], k.P[1][1])};
    const Ground ground(veh, person, k.pos(), c->cfg.obstacle_ground);
    const Axes body(veh.roll, veh.pitch, veh.yaw);
    count = points ? std::min(count, 4096) : 0;
    for (int32_t i = 0; i < count; ++i) {
        const Vec3 p = points[i].pos;
        if (!sane(p, 1e6)) continue;
        const double r = points[i].radius > 0 && points[i].radius < 5 ? points[i].radius : c->cfg.obstacle_radius;
        const Vec3 at = frame == DR_FRAME_NED ? p : frame == DR_FRAME_BODY ? veh.pos + body.turn(p) : cam.pos + p.x * cam.r + p.y * cam.d + p.z * cam.f;
        const double far = norm(at - veh.pos);
        if (far < c->cfg.obstacle_self_radius || far > 200) continue;
        c->map.look_through(frame == DR_FRAME_CAMERA ? cam.pos : veh.pos, at, r, t);
        // Above bushes next to the person everything behind them looks like a hillside, but what it has known as an obstacle stays one.
        if (ground.is_ground(at)) c->map.confirm(at, t);
        else if (!space.on_person(at, r)) c->map.add(at, r, t, veh.pos);
    }
}

void dr_core_set_mode(dr_core* c, int32_t mode) {
    if (c) c->mission.set_mode(mode);
}

int32_t dr_core_set_plan(dr_core* c, const dr_plan_item* items, int32_t item_count, const dr_vec3* path, int32_t point_count) {
    return c ? c->mission.set_plan(items, item_count, path, point_count) : -1;
}

void dr_core_plan_start(dr_core* c, double t) {
    if (c && dragon::sane(t, 1e12)) c->mission.plan_start(t);
}

void dr_core_plan_next(dr_core* c) {
    if (c) c->mission.plan_next();
}

void dr_core_mission(const dr_core* c, dr_mission_status* out) {
    if (!out) return;
    *out = dr_mission_status{};
    out->item = -1;
    out->return_eta = kNaN;
    if (c) {
        c->mission.report(*out);
        out->obstacle_count = c->map.size();
    }
    double nearest = kFar;
    if (c && c->history.has_vehicle()) {
        const Vec3 pos = c->history.newest_vehicle().pos;
        c->map.each([&](const Obstacle& o) { nearest = std::min(nearest, std::max(norm(o.pos - pos) - o.radius, 0.0)); });
    }
    out->nearest_obstacle = nearest < kFar ? nearest : kNaN;
}
