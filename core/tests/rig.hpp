// A small world for the tests: people, a camera and a vehicle that obeys the core.  Its projection is written
// independently of the core's.
#pragma once

#include <algorithm>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include "math.hpp"

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
using dragon::deg;
using dragon::Vec3;
using dragon::operator+;
using dragon::operator-;
using dragon::operator*;

struct Rng {
    std::mt19937_64 g;
    explicit Rng(unsigned long seed) : g(seed) {}
    double uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(g); }
    double gauss(double sigma = 1) { return std::normal_distribution<double>(0, sigma)(g); }
    int below(int n) { return std::uniform_int_distribution<int>(0, n - 1)(g); }
};

struct Mat3 { double m[3][3]; };
inline Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 c{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) c.m[i][j] += a.m[i][k] * b.m[k][j];
    return c;
}
inline Mat3 rot_z(double a) { return {{{std::cos(a), -std::sin(a), 0}, {std::sin(a), std::cos(a), 0}, {0, 0, 1}}}; }
inline Mat3 rot_y(double a) { return {{{std::cos(a), 0, std::sin(a)}, {0, 1, 0}, {-std::sin(a), 0, std::cos(a)}}}; }
inline Mat3 rot_x(double a) { return {{{1, 0, 0}, {0, std::cos(a), -std::sin(a)}, {0, std::sin(a), std::cos(a)}}}; }
inline Vec3 column(const Mat3& r, int j) { return {r.m[0][j], r.m[1][j], r.m[2][j]}; }

// Rotation whose columns are optical axis, image right and image down.
inline Mat3 camera_axes(double az, double el, double roll) { return rot_z(az) * rot_y(el) * rot_x(roll); }

struct Person {
    Vec3 pos, vel{0, 0, 0};
    double height = 1.75;
    double appearance = kNaN;
};

struct View {
    Vec3 pos;
    double az, el, roll = 0;
};

inline dr_detection box(double x0, double y0, double x1, double y1) { return {x0, y0, x1, y1, 0.9, kNaN, kNaN, kNaN, 0}; }

// Box of a person with a round head of 11 cm radius and shoes that reach 12 cm towards the camera and to both sides.
inline dr_detection look(const View& v, const Person& p) {
    const Mat3 r = camera_axes(v.az, v.el, v.roll);
    const auto project = [&](Vec3 q, double& x, double& y) {
        const Vec3 d = q - v.pos;
        const double z = dragon::dot(column(r, 0), d);
        x = dragon::dot(column(r, 1), d) / z;
        y = dragon::dot(column(r, 2), d) / z;
        return z;
    };
    double x0, y0, x1, y1, x, y;
    const double z = project(p.pos - Vec3{0, 0, p.height - 0.11}, x0, y0);
    const double a = std::atan2(p.pos.y - v.pos.y, p.pos.x - v.pos.x);
    project(p.pos, x1, y1);
    for (double forward : {-0.12, 0.12})
        for (double right : {-0.12, 0.12}) {
            project(p.pos + Vec3{forward * std::cos(a) - right * std::sin(a), forward * std::sin(a) + right * std::cos(a), 0}, x, y);
            y1 = std::max(y1, y);
        }
    const double u = 0.5 * (x0 + x1), half = 0.16 * p.height / z;
    dr_detection d = box(u - half, y0 - 0.11 / z, u + half, y1);
    d.appearance = p.appearance;
    return d;
}

inline dr_detection noisy(dr_detection d, Rng& rng, double share) {
    const double h = d.yn_max - d.yn_min;
    for (double* e : {&d.xn_min, &d.yn_min, &d.xn_max, &d.yn_max}) *e += rng.gauss(share * h);
    return d;
}

// Vehicle, camera and core in a closed loop: 100 Hz physics, 20 Hz video and control.
struct Loop {
    dr_config cfg;
    dr_core* core;
    Rng rng{1};
    std::vector<Person> people;
    std::vector<bool> hidden;
    Vec3 pos, vel{0, 0, 0};
    double yaw = 0, el = -0.2, t = 0, noise = 0;
    int armed = 1, guided = 1, ticks = 0;
    double roll = 0, pitch = 0, agl = kNaN;
    int seen = -1;              // person the core matched in the last frame
    dr_command cmd{};
    dr_subject subject{};
    dr_mission_status mission{};
    struct News { double t; int event, item; };
    std::vector<News> news;     // every event since the start
    struct Trunk { double x, y, r, top; };
    std::vector<Trunk> trunks;  // endless in depth; top = height above the datum
    double reach = 0;           // of the ring of distance sensors; 0 = none fitted
    bool silent = false;        // the ring has stopped reporting
    double clearance = 1e9;     // m, smallest distance between the vehicle's centre and a trunk so far

    explicit Loop(Vec3 start, int vehicle = DR_VEHICLE_S) : cfg(dr_vehicle_config(vehicle)), core(dr_core_create(&cfg)), pos(start) {}
    ~Loop() { dr_core_destroy(core); }
    Loop(const Loop&) = delete;
    Loop& operator=(const Loop&) = delete;

    void configure(const dr_config& c) { cfg = c; dr_core_set_config(core, &c); }
    int add(Person p) { people.push_back(p); hidden.push_back(false); return static_cast<int>(people.size()) - 1; }

    void telemetry() {
        const dr_vehicle_state s{t, pos, vel, roll, pitch, yaw, agl, armed, guided};
        dr_core_set_vehicle(core, &s);
        const dr_camera_attitude a{t, el, 0, kNaN};
        dr_core_set_camera(core, &a);
    }
    // Detections of everybody in view, in random order; who[i] is the person behind detection i.
    std::vector<dr_detection> detections(std::vector<int>& who) {
        std::vector<dr_detection> out;
        who.clear();
        for (size_t i = 0; i < people.size(); ++i) {
            const Vec3 d = people[i].pos - pos;
            const double off = dragon::wrap(std::atan2(d.y, d.x) - yaw);
            if (hidden[i] || std::fabs(off) > deg(50)) continue;
            const size_t at = static_cast<size_t>(rng.below(static_cast<int>(out.size()) + 1));
            out.insert(out.begin() + static_cast<long>(at), noisy(look({pos, yaw, el}, people[i]), rng, noise));
            who.insert(who.begin() + static_cast<long>(at), static_cast<int>(i));
        }
        return out;
    }
    void face(int person) {
        const Vec3 d = people[static_cast<size_t>(person)].pos - Vec3{0, 0, 0.9} - pos;
        yaw = std::atan2(d.y, d.x);
        el = dragon::elevation_of(d);
    }
    bool lock(int person) {
        telemetry();
        std::vector<int> who;
        const std::vector<dr_detection> d = detections(who);
        for (size_t i = 0; i < who.size(); ++i)
            if (who[i] == person) return dr_core_lock(core, t, d.data(), static_cast<int>(d.size()), static_cast<int>(i)) >= 0;
        return false;
    }
    void set_shot(const dr_shot& s) { dr_core_set_shot(core, t, &s); }
    void look_around() {
        std::vector<dr_obstacle> out;
        for (const Trunk& k : trunks) {
            const double dx = k.x - pos.x, dy = k.y - pos.y, d = std::hypot(dx, dy), far = d - k.r;
            for (double z = pos.z - 1; far < reach && z <= pos.z + 1; z += 0.5)
                if (-z < k.top) out.push_back({{pos.x + dx * far / d, pos.y + dy * far / d, z}, 0.1});
        }
        dr_core_obstacles(core, 0, DR_FRAME_NED, t, out.data(), static_cast<int>(out.size()));
    }
    int count(int event) const { return static_cast<int>(std::count_if(news.begin(), news.end(), [&](const News& n) { return n.event == event; })); }
    double when(int event) const {      // time of the first one, or infinity
        for (const News& n : news)
            if (n.event == event) return n.t;
        return kInf;
    }

    // One tick of 10 ms.
    void tick() {
        constexpr double dt = 0.01;
        t += dt;
        for (Person& p : people) p.pos = p.pos + dt * p.vel;
        const Vec3 want = cmd.valid ? cmd.vel : Vec3{0, 0, 0};
        vel = vel + (dt / 0.3) * (want - vel);
        pos = pos + dt * vel;
        yaw = dragon::wrap(yaw + dt * cmd.yaw_rate);
        el += (cmd.cam_elevation - el) * dt / 0.1;
        for (const Trunk& k : trunks)
            clearance = std::min(clearance, std::hypot(std::max(std::hypot(k.x - pos.x, k.y - pos.y) - k.r, 0.0), std::max(-pos.z - k.top, 0.0)));
        ++ticks;
        if (ticks % 2 == 0) telemetry();
        if (reach > 0 && !silent && ticks % 10 == 0) look_around();
        if (ticks % 5 == 0) {
            std::vector<int> who;
            const std::vector<dr_detection> d = detections(who);
            const int k = dr_core_frame(core, t, d.data(), static_cast<int>(d.size()));
            seen = k >= 0 ? who[static_cast<size_t>(k)] : -1;
            cmd = dr_core_step(core, t);
            subject = dr_core_subject(core);
            dr_core_mission(core, &mission);
            for (int bit = 0; bit < 6; ++bit)
                if (cmd.events >> bit & 1) news.push_back({t, 1 << bit, mission.item});
        }
    }
    void run(double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100 + 0.5); ++i) tick(); }
    double distance(int person = 0) const {
        const Vec3 d = people[static_cast<size_t>(person)].pos - pos;
        return std::hypot(d.x, d.y);
    }
};

inline dr_shot tripod() { return {DR_AZ_FREE, 1, kNaN, kNaN, kNaN, 0, 0, 0, 0, 0, 0}; }
inline dr_shot station(int ref, double distance, double height, double azimuth) { return {ref, 0, distance, height, azimuth, 0, 0, 0, 0, 0, 0}; }
