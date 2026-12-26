// C ABI: input checks, time keeping and defaults around the tracker and the planner.
#include "dragon_core.h"

#include <limits>
#include <new>

#include "planner.hpp"
#include "tracker.hpp"

using namespace dragon;

struct dr_core {
    dr_config cfg{};
    History history;
    Tracker tracker;
    Planner planner;
    dr_subject subject{};
    double now = 0;        // time of the last step
    bool stepped = false;

    // Samples far from the time of the last step are glitches.
    bool plausible(double t) const { return sane(t, 1e12) && (!stepped || std::fabs(t - now) <= 5.0); }
};

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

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
    fix(c.vehicle_radius, 0.02, 5, def.vehicle_radius);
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
    return c;
}

double ground_z(const dr_core& c, double t) {
    dr_vehicle_state s;
    return c.history.vehicle_at(t, kMaxExtrapolation, s) && std::isfinite(s.agl) ? s.pos.z + s.agl : 0.0;
}

void publish(dr_core& c, const Track& k, int status, double t) {
    dr_subject& s = c.subject;
    s = dr_subject{};
    s.t = t;
    s.status = status;
    if (status == DR_TRACK_IDLE) return;
    s.pos = k.pos();
    s.vel = k.vel();
    s.pos_sigma = std::sqrt(0.5 * (k.P[0][0] + k.P[1][1]) + std::hypot(0.5 * (k.P[0][0] - k.P[1][1]), k.P[0][1]));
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
    l.max_alt_above_home = 100.0;
    l.max_radius_from_home = large ? 140.0 : 50.0;
    l.max_speed_xy = large ? 12.0 : 4.0;
    l.max_speed_up = large ? 3.0 : 2.0;
    l.max_speed_down = large ? 1.5 : 1.2;
    l.min_agl = large ? 2.0 : 1.0;
    l.max_accel = large ? 2.5 : 2.0;
    l.max_accel_z = 1.0;
    l.max_yaw_rate = large ? 1.2 : 1.6;
    l.cam_elevation_min = deg(-90);
    l.cam_elevation_max = deg(30);
    l.max_cam_rate = 1.5;
    l.max_tilt = deg(large ? 55 : 40);
    c.vehicle_radius = large ? 0.27 : 0.20;
    c.obstacle_margin = large ? 2.03 : 1.10;
    c.obstacle_radius = 0.1;
    c.obstacle_self_radius = large ? 0.35 : 0.28;
    c.obstacle_memory = 15.0;
    c.obstacle_brake = large ? 2.0 : 1.5;
    c.obstacle_ground = large ? 1.0 : 0.5;
    c.sense_range = 2.5;
    c.depth_range = 5.0;
    c.depth_half_fov = deg(30);
    c.return_distance = large ? 9.0 : 4.0;
    c.return_height = large ? 4.0 : 2.0;
    c.return_speed = large ? 6.0 : 2.5;
    c.search_time = 25.0;
    c.stuck_time = 4.0;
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
    dr_vehicle_state s = *in;
    if (!(s.agl >= 0 && s.agl < 1e4)) s.agl = kNaN;
    Vec3 pivot, shift;
    double turn = 0;
    if (c->history.absorb_reset(s, pivot, shift, turn)) c->tracker.rebase(pivot, shift, turn);
    c->history.add_vehicle(s);
}

void dr_core_set_camera(dr_core* c, const dr_camera_attitude* in) {
    if (!c || !in || !c->plausible(in->t) || !dragon::sane(in->elevation, 10) || !dragon::sane(in->roll, 10)) return;
    dr_camera_attitude a = *in;
    if (!dragon::sane(a.yaw, 1e3)) a.yaw = kNaN;
    c->history.add_camera(a);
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
    c->planner.restart();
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
    c->planner.set_shot(t, s);
}

dr_command dr_core_step(dr_core* c, double t) {
    dr_command none{};
    if (!c || !dragon::sane(t, 1e12)) return none;
    if (c->stepped && t < c->now - 1.0) {  // the caller restarted its clock: nothing stored is valid any more
        c->history.clear();
        c->tracker.release();
        c->planner.disengage();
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
    in.have_camera = c->history.pose_at(t, 0.5, in.cam);
    if (!in.have_camera) in.cam.az = in.veh.yaw;
    const Track k = c->tracker.predicted(t);
    c->tracker.update_course(k, in.status == DR_TRACK_TRACKING, dt);
    in.pos = k.pos();
    in.vel = k.vel();
    in.body_height = c->tracker.body_height(k);
    in.pos_var[0] = k.P[0][0];
    in.pos_var[1] = k.P[0][1];
    in.pos_var[2] = k.P[1][1];
    in.course = c->tracker.course();
    in.course_valid = c->tracker.course_valid();

    const dr_command cmd = c->planner.step(in, c->cfg, t, dt);
    publish(*c, k, in.status, t);
    none.t = t;
    return finite(cmd) ? cmd : none;
}

dr_subject dr_core_subject(const dr_core* c) { return c ? c->subject : dr_subject{}; }

void dr_core_obstacles(dr_core*, int32_t, int32_t, double, const dr_obstacle*, int32_t) {}

void dr_core_set_mode(dr_core*, int32_t) {}

int32_t dr_core_set_plan(dr_core*, const dr_plan_item*, int32_t, const dr_vec3*, int32_t) { return 0; }

void dr_core_plan_start(dr_core*, double) {}

void dr_core_plan_next(dr_core*) {}

void dr_core_mission(const dr_core*, dr_mission_status* out) {
    if (!out) return;
    *out = dr_mission_status{};
    out->item = -1;
    out->return_eta = out->nearest_obstacle = kNaN;
}
