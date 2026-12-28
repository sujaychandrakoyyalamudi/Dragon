#include "doctest.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <vector>

#include "rig.hpp"

extern std::atomic<long> allocations;
extern "C" unsigned c_struct_size(int n);

TEST_CASE("struct sizes agree between C, C++ and the library") {
    CHECK(dr_abi_version() == DR_CORE_ABI_VERSION);
    int n = 0;
    for (; dr_abi_struct_size(n) != 0; ++n) CHECK(dr_abi_struct_size(n) == c_struct_size(n));
    CHECK(n == 12);
    CHECK(c_struct_size(n) == 0);
    CHECK(dr_abi_struct_size(-1) == 0);
}

TEST_CASE("null pointers do nothing") {
    dr_core_destroy(nullptr);
    dr_core_set_config(nullptr, nullptr);
    dr_core_set_vehicle(nullptr, nullptr);
    dr_core_set_camera(nullptr, nullptr);
    dr_core_set_shot(nullptr, 0, nullptr);
    CHECK(dr_core_lock(nullptr, 0, nullptr, 0, 0) == -1);
    CHECK(dr_core_frame(nullptr, 0, nullptr, 0) == -1);
    CHECK(dr_core_step(nullptr, 0).valid == 0);
    CHECK(dr_core_subject(nullptr).status == DR_TRACK_IDLE);
    dr_core* c = dr_core_create(nullptr);
    REQUIRE(c != nullptr);
    dr_core_set_vehicle(c, nullptr);
    dr_core_set_camera(c, nullptr);
    dr_core_set_shot(c, 0, nullptr);
    CHECK(dr_core_lock(c, 0, nullptr, 3, 1) == -1);
    CHECK(dr_core_frame(c, 0, nullptr, 5) == -1);
    CHECK(dr_core_step(c, 0).valid == 0);
    dr_core_destroy(c);
}

TEST_CASE("the first step works without any input, and refused locks stay refused") {
    dr_core* c = dr_core_create(nullptr);
    const dr_detection d = box(-0.1, -0.2, 0.1, 0.2);
    CHECK(dr_core_lock(c, 0, &d, 1, 0) == -1);      // no pose for this time
    CHECK(dr_core_subject(c).status == DR_TRACK_IDLE);
    const dr_vehicle_state s{0, {0, 0, -2}, {0, 0, 0}, 0, 0, 0, kNaN, 1, 1};
    const dr_camera_attitude a{0, -0.2, 0, kNaN};
    dr_core_set_vehicle(c, &s);
    dr_core_set_camera(c, &a);
    CHECK(dr_core_lock(c, 0, &d, 1, 1) == -1);      // no such detection
    CHECK(dr_core_lock(c, 1.0, &d, 1, 0) == -1);    // the frame does not match the telemetry
    CHECK(dr_core_lock(c, 0, &d, 1, 0) == 0);
    CHECK(dr_core_subject(c).status == DR_TRACK_TRACKING);
    CHECK(dr_core_frame(c, 0.01, nullptr, 0) == -1);
    CHECK(dr_core_frame(c, 1.0, &d, 1) == -1);
    dr_core_destroy(c);
}

static void check_command(const dr_command& c, const dr_limits& l) {
    for (double v : {c.vel.x, c.vel.y, c.vel.z, c.yaw_rate, c.cam_elevation, c.cam_rate, c.pred_xn, c.pred_yn}) CHECK(std::isfinite(v));
    CHECK(std::hypot(c.vel.x, c.vel.y) <= l.max_speed_xy * (1 + 1e-6));
    CHECK(-c.vel.z <= l.max_speed_up + 1e-6);
    CHECK(c.vel.z <= l.max_speed_down + 1e-6);
    CHECK(std::fabs(c.yaw_rate) <= l.max_yaw_rate + 1e-6);
}

static void check_subject(const dr_subject& s) {
    for (double v : {s.pos.x, s.pos.y, s.pos.z, s.vel.x, s.vel.y, s.vel.z, s.pos_sigma, s.range, s.course, s.time_since_seen}) CHECK(std::isfinite(v));
}

TEST_CASE("garbage in, sense out") {
    Rng rng(30);
    const double odd[] = {kNaN, kInf, -kInf, 1e300, -1e300, 1e-300, 0, -0.0, 1e9, -1e9, 5e-324};
    const auto junk = [&](double sane) { return rng.below(12) ? sane : odd[rng.below(11)]; };
#ifdef DRAGON_SLOW_BUILD
    constexpr int kRuns = 60;
#else
    constexpr int kRuns = 300;
#endif
    int tracking = 0, modes[4] = {};
    for (int run = 0; run < kRuns; ++run) {
        dr_config cfg = dr_vehicle_config(rng.below(2));
        double* field = &cfg.subject_height;
        for (size_t i = 0; i < sizeof cfg / sizeof(double); ++i)
            if (rng.below(4) == 0) field[i] = rng.below(2) ? odd[rng.below(11)] : field[i] * rng.uniform(-1, 3);
        dr_core* c = dr_core_create(&cfg);
        double t = rng.uniform(-10, 10);
        for (int i = 0; i < 500; ++i) {
            t += rng.below(200) ? rng.uniform(0, 0.08) : rng.uniform(-20, 20);
            const dr_vehicle_state s{junk(t), {junk(rng.uniform(-50, 50)), junk(rng.uniform(-50, 50)), junk(-rng.uniform(0, 100))},
                                     {junk(rng.gauss(3)), junk(rng.gauss(3)), junk(rng.gauss(1))}, junk(rng.gauss(0.3)), junk(rng.gauss(0.3)),
                                     junk(rng.uniform(-7, 7)), junk(rng.uniform(0, 10)), rng.below(5) > 0, rng.below(5) > 0};
            dr_core_set_vehicle(c, &s);
            const dr_camera_attitude a{junk(t), junk(rng.uniform(-1.6, 0.6)), junk(rng.gauss(0.3)), rng.below(2) ? kNaN : junk(rng.uniform(-7, 7))};
            dr_core_set_camera(c, &a);
            dr_detection d[70];
            const int n = rng.below(20) ? rng.below(5) : 70;
            for (int k = 0; k < n; ++k) {
                const double x = rng.gauss(0.5), y = rng.gauss(0.4), h = rng.uniform(0.02, 0.5);
                d[k] = {junk(x), junk(y), junk(x + 0.4 * h), junk(y + h), junk(rng.uniform(0, 1)), junk(rng.uniform(0, 1)), junk(rng.uniform(1, 20)),
                        junk(rng.uniform(0, 1)), rng.below(17) - 1};
            }
            if (rng.below(40) == 0) dr_core_lock(c, junk(t), d, n, rng.below(n + 2) - 1);
            const int m = dr_core_frame(c, junk(t - rng.uniform(0, 0.15)), d, rng.below(50) ? n : -3);
            CHECK(m >= -1);
            CHECK(m < std::max(n, 1));
            if (rng.below(30) == 0) {
                const dr_shot shot{rng.below(6) - 1, rng.below(2), junk(rng.uniform(0, 30)), junk(rng.uniform(0, 30)), junk(rng.uniform(-9, 9)), junk(rng.gauss(1)),
                                   junk(rng.gauss(1)), junk(rng.gauss(1)), junk(rng.uniform(0, 9)), junk(rng.gauss(0.2)), junk(rng.gauss(0.2))};
                dr_core_set_shot(c, junk(t), &shot);
            }
            if (rng.below(3) == 0) {
                dr_obstacle points[80];
                const int many = rng.below(80);
                for (int k = 0; k < many; ++k)
                    points[k] = {{junk(rng.uniform(-9, 9)), junk(rng.uniform(-9, 9)), junk(rng.uniform(-9, 9))}, junk(rng.uniform(0, 0.3))};
                dr_core_obstacles(c, rng.below(7) - 1, rng.below(5) - 1, junk(t - rng.uniform(0, 0.2)), points, rng.below(50) ? many : -5);
            }
            if (rng.below(60) == 0) {
                dr_plan_item items[6];
                dr_vec3 way[9];
                for (dr_vec3& p : way) p = {rng.uniform(-40, 40), rng.uniform(-40, 40), -rng.uniform(1, 20)};
                if (rng.below(3) == 0) way[rng.below(9)].y = junk(1);
                for (dr_plan_item& it : items) {
                    it = dr_plan_item{};
                    it.kind = rng.below(4), it.tag = rng.below(9), it.duration = rng.uniform(0, 3), it.shot = tripod();
                    it.path_first = rng.below(5), it.path_count = 1 + rng.below(4), it.path_frame = rng.below(2), it.speed = rng.uniform(0.5, 9), it.aim = rng.below(3);
                    if (rng.below(9) == 0) it.kind = rng.below(9) - 2, it.duration = junk(1), it.path_count = rng.below(20) - 3, it.speed = junk(1), it.aim_point.z = junk(0);
                }
                dr_core_set_plan(c, items, rng.below(8) - 1, way, 9);
                dr_core_plan_start(c, junk(t));
            }
            if (rng.below(50) == 0) dr_core_plan_next(c);
            if (rng.below(80) == 0) dr_core_set_mode(c, rng.below(7) - 1);
            const dr_command cmd = dr_core_step(c, junk(t));
            dr_mission_status status;
            dr_core_mission(c, &status);
            CHECK(status.mode == cmd.mode);
            CHECK(status.mode >= DR_MODE_SHOT);
            CHECK(status.mode <= DR_MODE_HOLD);
            CHECK(status.item_progress >= 0);
            CHECK(status.item_progress <= 1);
            CHECK(std::isfinite(status.item_elapsed));
            CHECK(std::isfinite(dragon::norm(status.home_point)));
            CHECK_FALSE(std::isinf(status.return_eta));
            CHECK(status.obstacle_count <= 2048);
            modes[status.mode] += 1;
            // Limits as the core has corrected them: at most these.
            dr_limits l{};
            l.max_speed_xy = 40, l.max_speed_up = l.max_speed_down = 20, l.max_yaw_rate = 10;
            check_command(cmd, l);
            const dr_subject seen = dr_core_subject(c);
            check_subject(seen);
            tracking += seen.status == DR_TRACK_TRACKING;
        }
        dr_core_destroy(c);
    }
    CHECK(tracking > 1000);
    for (int n : modes) CHECK(n > 500);
}

TEST_CASE("bad settings are replaced by defaults") {
    dr_config cfg = dr_vehicle_config(DR_VEHICLE_S);
    cfg.limits.max_speed_xy = kNaN;
    cfg.limits.max_accel = -4;
    cfg.pos_gain = kInf;
    cfg.careful_ceiling = kNaN;             // 3 m
    Loop l({-9, 0, -3});
    cfg.scan_range = l.reach = 6;
    l.configure(cfg);
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.set_shot(station(DR_AZ_FREE, 5, 7, kNaN));
    l.run(12);
    CHECK(l.distance() == doctest::Approx(5).epsilon(0.05));
    CHECK(-l.pos.z == doctest::Approx(3).epsilon(0.05));
}

// Plays a fixed scene and records every output.
static std::vector<unsigned char> replay(dr_core* c, dr_core* other) {
    std::vector<unsigned char> out;
    Rng rng(31);
    const auto keep = [&](const auto& v) { const auto* p = reinterpret_cast<const unsigned char*>(&v); out.insert(out.end(), p, p + sizeof v); };
    for (int i = 0; i < 1500; ++i) {
        const double t = 0.02 * i;
        for (dr_core* k : {c, other}) {
            if (!k) continue;
            const double shift = k == c ? 0 : 3;    // the second core lives in another scene
            const dr_vehicle_state s{t, {shift + 0.3 * t, 0, -3}, {0.3, 0, 0}, 0.05 * std::sin(t), 0.02, 0.1 * std::sin(0.4 * t), 3, 1, 1};
            const dr_camera_attitude a{t, -0.25, 0.05 * std::sin(t), kNaN};
            dr_core_set_vehicle(k, &s);
            dr_core_set_camera(k, &a);
        }
        dr_detection d[2] = {look({{0.3 * t, 0, -3}, 0.1 * std::sin(0.4 * t), -0.25}, {{6 + 0.5 * t, 0, 0}}), look({{0.3 * t, 0, -3}, 0.1 * std::sin(0.4 * t), -0.25}, {{8, 0.4 * t - 3, 0}})};
        for (dr_detection& e : d) e = noisy(e, rng, 0.02);
        if (i == 3) {
            const dr_shot shot = station(DR_AZ_FREE, 5, 2.5, kNaN);
            for (dr_core* k : {c, other})
                if (k) { dr_core_lock(k, t, d, 2, 0); dr_core_set_shot(k, t, &shot); }
        }
        if (i > 3 && i % 2 == 0) keep(dr_core_frame(c, t, d, 2));
        if (i > 3 && i % 2 == 0 && other) dr_core_frame(other, t, d, 2);
        if (i % 3 == 0) {
            const dr_command m = dr_core_step(c, t);
            const dr_subject s = dr_core_subject(c);
            for (double v : {m.t, m.vel.x, m.vel.y, m.vel.z, m.yaw_rate, m.cam_elevation, m.cam_rate, m.pred_xn, m.pred_yn, s.pos.x, s.pos.y, s.pos.z, s.vel.x, s.vel.y,
                             s.pos_sigma, s.range, s.course}) keep(v);
            keep(m.limit_flags);
            keep(s.status);
            if (other) dr_core_step(other, t);
        }
    }
    return out;
}

TEST_CASE("equal inputs give bit-identical outputs, also next to a second core") {
    dr_core *a = dr_core_create(nullptr), *b = dr_core_create(nullptr), *c = dr_core_create(nullptr);
    const auto first = replay(a, nullptr), second = replay(b, c);
    CHECK(first.size() > 10000);
    CHECK(first == second);
    for (dr_core* k : {a, b, c}) dr_core_destroy(k);
}

TEST_CASE("no allocation after create, and a step is fast") {
    dr_core* c = dr_core_create(nullptr);
    Rng rng(32);
    std::vector<dr_detection> d;
    d.reserve(12);
    std::vector<double> step(20000);
    double frame = 0;
    int frames = 0;
    const long before = allocations;
    using Clock = std::chrono::steady_clock;
    const auto micros = [](Clock::duration x) { return std::chrono::duration<double, std::micro>(x).count(); };
    for (int i = 0; i < 20000; ++i) {
        const double t = 0.05 * i;
        const dr_vehicle_state s{t, {0, 0, -3}, {0, 0, 0}, 0.02, 0.02, 0, 3, 1, 1};
        const dr_camera_attitude a{t, -0.25, 0.02, kNaN};
        dr_core_set_vehicle(c, &s);
        dr_core_set_camera(c, &a);
        d.clear();
        for (int k = 0; k < 12; ++k) d.push_back(noisy(look({{0, 0, -3}, 0, -0.25}, {{6 + 0.8 * k, k - 6.0 + std::sin(0.3 * t + k), 0}}), rng, 0.02));
        if (i == 0) {
            const dr_shot shot = station(DR_AZ_WORLD, 6, 3, kNaN);
            dr_core_set_shot(c, t, &shot);
            REQUIRE(dr_core_lock(c, t, d.data(), 12, 6) == 6);
        }
        const auto t0 = Clock::now();
        dr_core_frame(c, t, d.data(), 12);
        const auto t1 = Clock::now();
        const dr_command m = dr_core_step(c, t);
        const auto t2 = Clock::now();
        CHECK_UNARY(m.valid == 1);
        frame += micros(t1 - t0), ++frames;
        step[static_cast<size_t>(i)] = micros(t2 - t1);
    }
    const long during = allocations - before;
    CHECK(during == 0);
    double sum = 0;
    for (double v : step) sum += v;
    std::sort(step.begin(), step.end());
    MESSAGE("dr_core_step " << sum / 20000 << " us on average, 99 % below " << step[19800] << " us; dr_core_frame with 12 people " << frame / frames << " us");
#ifndef DRAGON_SLOW_BUILD
    CHECK(sum / 20000 < 50);
    CHECK(step[19800] < 50);
#endif
    dr_core_destroy(c);
}

TEST_CASE("a full obstacle memory and a search for a way in every step are still fast") {
    // Inside a round hall whose walls and columns fill the memory, on the way to a place outside.
    dr_config cfg = dr_vehicle_config(DR_VEHICLE_L);
    cfg.obstacle_memory = 1000;
    cfg.limits.max_height = 6;
    dr_core* c = dr_core_create(&cfg);
    Rng rng(33);
    std::vector<dr_obstacle> points(448);
    dr_plan_item item{};
    item.kind = DR_ITEM_PATH, item.path_count = 1, item.speed = 5, item.aim = DR_AIM_AHEAD;
    const dr_vec3 goal{40, 0, -5};
    REQUIRE(dr_core_set_plan(c, &item, 1, &goal, 1) == 0);
    dr_core_plan_start(c, 0);
    using Clock = std::chrono::steady_clock;
    const auto micros = [](Clock::duration x) { return std::chrono::duration<double, std::micro>(x).count(); };
    std::vector<double> step(2000), scan(1000);
    const long before = allocations;
    for (int i = 0; i < 2000; ++i) {
        const double t = 0.05 * i;
        const dr_vehicle_state s{t, {rng.gauss(0.1), rng.gauss(0.1), -5}, {0, 0, 0}, 0, 0, 0, 5, 1, 1};
        const dr_camera_attitude a{t, -0.25, 0, kNaN};
        dr_core_set_vehicle(c, &s);
        dr_core_set_camera(c, &a);
        if (i % 2 == 0) {
            for (dr_obstacle& o : points) {
                const double az = rng.uniform(-dragon::kPi, dragon::kPi), r = rng.below(3) ? 11 : rng.uniform(6, 11);
                o = {{r * std::cos(az), r * std::sin(az), -rng.uniform(1.2, 9)}, 0.2};
            }
            const auto t0 = Clock::now();
            dr_core_obstacles(c, 0, DR_FRAME_NED, t, points.data(), 448);
            scan[static_cast<size_t>(i / 2)] = micros(Clock::now() - t0);
        }
        const auto t0 = Clock::now();
        const dr_command m = dr_core_step(c, t);
        step[static_cast<size_t>(i)] = micros(Clock::now() - t0);
        CHECK_UNARY(m.valid == 1);
    }
    const long during = allocations - before;
    CHECK(during == 0);
    dr_mission_status status;
    dr_core_mission(c, &status);
    CHECK(status.obstacle_count > 1500);
    const auto mean = [](const std::vector<double>& v) { double sum = 0; for (double x : v) sum += x; return sum / static_cast<double>(v.size()); };
    const double steps = mean(step), scans = mean(scan);
    std::sort(step.begin(), step.end());
    std::sort(scan.begin(), scan.end());
    MESSAGE(status.obstacle_count << " cells: dr_core_step " << steps << " us on average, at most " << step.back() << "; dr_core_obstacles with 448 points " << scans
            << " us, at most " << scan.back());
#ifndef DRAGON_SLOW_BUILD
    CHECK(steps < 1000);
    CHECK(step[1980] < 5000);
    CHECK(scans < 1000);
#endif
    dr_core_destroy(c);
}

TEST_CASE("the caller may restart its clock") {
    Loop l({-6, 0, -2.5});
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(10);
    CHECK(l.subject.status == DR_TRACK_TRACKING);
    l.t = 0;
    l.run(0.5);
    CHECK(l.subject.status == DR_TRACK_IDLE);
    CHECK(l.cmd.valid == 1);
    REQUIRE(l.lock(0));
    l.run(1);
    CHECK(l.subject.status == DR_TRACK_TRACKING);
}
