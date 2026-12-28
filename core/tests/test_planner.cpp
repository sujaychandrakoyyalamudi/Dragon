#include "doctest.h"

#include "planner.hpp"
#include "rig.hpp"

using namespace dragon;

template <class F>
static void each_velocity(double vmax, F&& f) {
    for (int x = -50; x <= 50; ++x)
        for (int y = -50; y <= 50; ++y)
            if (x * x + y * y <= 2500) f(Vec2{x * vmax / 50, y * vmax / 50});
}

static bool keeps(const Barrier* b, int n, Vec2 v) {
    for (int i = 0; i < n; ++i)
        if (dot(b[i].a, v) > b[i].b) return false;
    return true;
}

// A planner that flies one shot in an open field.
struct Flyer {
    Planner planner;
    Station shot;
    ObstacleMap map;
    explicit Flyer(const dr_shot& s) { shot.set(0, s); }
    dr_command step(const PlanInput& in, const dr_config& cfg, double t, double dt) {
        Task task;
        task.move = Task::kStation;
        task.station = &shot;
        return planner.step(in, task, map, cfg, t, dt);
    }
};

TEST_CASE("closest_allowed finds the closest velocity that keeps all limits") {
    Rng rng(20);
    int infeasible = 0;
    for (int i = 0; i < 4000; ++i) {
        const double vmax = rng.uniform(1, 12);
        const int n = rng.below(4);
        Barrier b[3], given[3];
        for (int k = 0; k < n; ++k) {
            const double a = rng.uniform(-kPi, kPi);
            given[k] = b[k] = {{std::cos(a), std::sin(a)}, rng.uniform(-1.2, 1.0) * vmax, 1u << k, k};
        }
        const Vec2 wanted{rng.uniform(-1.5, 1.5) * vmax, rng.uniform(-1.5, 1.5) * vmax};
        uint32_t flags = 0;
        const Vec2 v = closest_allowed(wanted, b, n, vmax, flags);
        CHECK(norm(v) <= vmax * (1 + 1e-6));
        // Compare with a grid over the disc.  The first limit that cannot be met together with those before it has to be
        // met as well as on any grid point that keeps those.
        int first = 0;
        double least = kInf, closest = kInf;
        for (; first < n; ++first) {
            least = kInf;
            each_velocity(vmax, [&](Vec2 g) { if (keeps(given, first, g)) least = std::min(least, dot(given[first].a, g)); });
            if (least > given[first].b) break;
        }
        for (int k = 0; k < first; ++k) CHECK(dot(given[k].a, v) <= given[k].b + 1e-6);
        if (first < n) {
            ++infeasible;
            CHECK(dot(given[first].a, v) <= least + 1e-6);
            continue;
        }
        each_velocity(vmax, [&](Vec2 g) { if (keeps(given, n, g)) closest = std::min(closest, norm(g - wanted)); });
        CHECK(norm(v - wanted) <= closest + 1e-9);
        if (flags == 0) CHECK(norm(v - wanted) <= std::max(norm(wanted) - vmax, 0.0) + 1e-9);
    }
    CHECK(infeasible > 100);
}

// ------------------------------------------------------------------------------------- limits under random input

static dr_config random_config(Rng& rng) {
    dr_config c = open_field(rng.below(2));     // there are no sensors here
    dr_limits& l = c.limits;
    if (rng.below(2)) {
        l.min_distance = rng.uniform(1, 15);
        l.max_distance = l.min_distance * rng.uniform(1.3, 8);
        l.min_height = rng.uniform(-2, 5);
        l.max_height = l.min_height + rng.uniform(1, 50);
        l.max_alt_above_home = rng.uniform(5, 120);
        l.max_radius_from_home = rng.uniform(10, 200);
        l.max_speed_xy = rng.uniform(1, 15);
        l.max_speed_up = rng.uniform(0.5, 5);
        l.max_speed_down = rng.uniform(0.5, 4);
        l.min_agl = rng.uniform(0, 5);
        l.max_accel = rng.uniform(0.5, 6);
        l.max_accel_z = rng.uniform(0.5, 4);
        c.pos_gain = rng.uniform(0.2, 2);
        c.vel_feedforward = rng.uniform(0, 1);
    }
    return c;
}

static dr_shot random_shot(Rng& rng) {
    const auto maybe = [&](double v) { return rng.below(4) ? v : kNaN; };
    return {rng.below(3), rng.below(8) == 0, maybe(rng.uniform(0, 80)), maybe(rng.uniform(-5, 80)), maybe(rng.uniform(-kPi, kPi)),
            rng.below(2) * rng.uniform(-4, 4), rng.below(2) * rng.uniform(-3, 3), rng.below(2) * rng.uniform(-2, 2), rng.below(2) * rng.uniform(1, 20),
            rng.uniform(-0.4, 0.4), rng.uniform(-0.2, 0.2)};
}

TEST_CASE("every safety limit holds for random states") {
    Rng rng(21);
    long steps = 0, keep_out_active = 0, fence_active = 0, ceiling_active = 0, ground_active = 0, given_up = 0, inside = 0;
    for (int run = 0; run < 6000; ++run) {
        const dr_config cfg = random_config(rng);
        const dr_limits& l = cfg.limits;
        Flyer planner(random_shot(rng));
        PlanInput in{};
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        const double a = rng.uniform(-kPi, kPi), r = rng.uniform(0, 1.2) * l.max_radius_from_home, b = rng.uniform(-kPi, kPi), d = rng.uniform(0.1, 3) * l.min_distance;
        in.veh.pos = {r * std::cos(a), r * std::sin(a), -rng.uniform(0, 1.2) * l.max_alt_above_home};
        in.veh.vel = {rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-2, 2)};
        in.veh.armed = in.veh.guided = 1;
        in.veh.agl = rng.below(3) ? rng.uniform(0, 4) * std::max(l.min_agl, 0.5) : kNaN;
        in.terrain_rate = std::isfinite(in.veh.agl) ? rng.uniform(-1.5, 1.5) : 0;
        in.pos = {in.veh.pos.x + d * std::cos(b), in.veh.pos.y + d * std::sin(b), in.veh.pos.z + rng.uniform(-3, 30)};
        in.vel = {rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-0.5, 0.5)};
        in.body_height = 1.75;
        in.status = rng.below(4) ? DR_TRACK_TRACKING : rng.below(5);
        const double sx = rng.uniform(0.05, 2), sy = rng.uniform(0.05, 2);
        in.pos_var[0] = sx * sx, in.pos_var[1] = rng.uniform(-0.9, 0.9) * sx * sy, in.pos_var[2] = sy * sy;
        in.course = rng.uniform(-kPi, kPi);
        in.course_valid = rng.below(2);
        Vec2 last{};
        double last_up = 0;
        for (int step = 0; step < 12; ++step, ++steps) {
            const double dt = 0.05, t = dt * step;
            in.veh.t = t;
            in.veh.roll = rng.uniform(-0.6, 0.6), in.veh.pitch = rng.uniform(-0.6, 0.6), in.veh.yaw = rng.uniform(-kPi, kPi);
            in.cam.pos = in.veh.pos;
            in.cam.el = rng.uniform(-1.5, 0.5), in.cam.az = in.veh.yaw;
            in.cam.set_axes();
            const dr_command c = planner.step(in, cfg, t, dt);
            REQUIRE(c.valid == 1);
            const Vec2 v{c.vel.x, c.vel.y}, vs{in.vel.x, in.vel.y}, here{in.veh.pos.x, in.veh.pos.y}, moving{in.veh.vel.x, in.veh.vel.y};
            const double up = -c.vel.z, brake = 0.6 * l.max_accel, brake_z = 0.6 * l.max_accel_z, eps = 1e-6;
            const bool tracked = in.status == DR_TRACK_TRACKING || in.status == DR_TRACK_COASTING;
            const auto allowed_speed = [&](double room, double closing, double accel) {
                const double s = braking_speed(room - 0.4 * std::max(closing, 0.0), cfg.pos_gain, accel);
                return tracked ? s : std::max(s, 0.0);
            };
            CHECK(norm(v) <= l.max_speed_xy * (1 + 1e-6));
            CHECK(up <= l.max_speed_up + eps);
            CHECK(up >= -l.max_speed_down - eps);
            CHECK(std::fabs(c.yaw_rate) <= l.max_yaw_rate + eps);
            CHECK(std::fabs(c.cam_rate) <= l.max_cam_rate + eps);
            const double tilt = cradle_tilt(in.veh.roll, in.veh.pitch, c.cam_elevation);
            CHECK(tilt >= l.cam_elevation_min - 1e-3);
            CHECK(tilt <= l.cam_elevation_max + 1e-3);

            Vec2 out{};
            double need = -kInf, circle = 0;        // smallest outward speed the keep-out radius asks for, and that radius
            if (tracked || in.status == DR_TRACK_SEARCHING) {
                const Vec2 rel{here.x - in.pos.x, here.y - in.pos.y};
                const double dist = norm(rel);
                if (dist > 0.3) {
                    out = (1 / dist) * rel;
                    const double var = sq(out.x) * in.pos_var[0] + 2 * out.x * out.y * in.pos_var[1] + sq(out.y) * in.pos_var[2];
                    circle = l.min_distance + std::min(std::sqrt(var), 0.1 * l.min_distance);
                    need = dot(out, vs) - braking_speed(dist - circle - 0.4 * std::max(dot(out, vs) - dot(out, moving), 0.0), cfg.pos_gain, brake);
                    if (!tracked) need = std::min(need, 0.0);  // nobody pushes the vehicle who may not be there
                    CHECK(dot(out, v) >= std::min(need, l.max_speed_xy) - eps);
                    keep_out_active += dot(out, v) < need + 1e-3;
                } else {
                    continue;
                }
            }
            const double home = norm(here);
            if (home > 0.1) {
                const Vec2 away = (1 / home) * here;
                const double most = allowed_speed(l.max_radius_from_home - home, dot(away, moving), brake);
                double least = -l.max_speed_xy;     // what the keep-out radius leaves possible at twice the speed that one of the two asks for
                if (tracked && need > -l.max_speed_xy) {
                    least = kInf;
                    const double fast = std::min(std::max({0.5, 2 * need, -2 * most}), l.max_speed_xy), n = std::min(need, fast), side = std::sqrt(std::max(sq(fast) - n * n, 0.0));
                    for (int k = 0; k < 720; ++k) {
                        const Vec2 g{fast * std::cos(k * kPi / 360), fast * std::sin(k * kPi / 360)};
                        if (dot(out, g) >= n) least = std::min(least, dot(away, g));
                    }
                    for (double s : {-side, side}) least = std::min(least, dot(away, n * out + s * Vec2{-out.y, out.x}));
                }
                CHECK(dot(away, v) <= std::max(most, least) + 1e-3 * l.max_speed_xy);
                fence_active += dot(away, v) > most - 1e-3;
                given_up += least > most;
            }
            // The highest level that is allowed: over the person's feet or the ground below, whichever is higher, or over home.
            const double aside = std::hypot(here.x - in.pos.x, here.y - in.pos.y);
            double ground = in.status == DR_TRACK_IDLE ? kInf : in.pos.z;
            if (std::isfinite(in.veh.agl) && (in.status == DR_TRACK_IDLE || aside >= 0.8)) ground = std::min(ground, in.veh.pos.z + in.veh.agl);
            const double spare = in.veh.pos.z - ((ground < kInf ? ground : 0) - l.max_height);      // m up to there
            const auto climb_to = [&](double room, double lifts = 0) {
                return std::max(lifts + braking_speed(room - 0.4 * std::max(-in.veh.vel.z - lifts, 0.0), cfg.pos_gain, brake_z), 0.0);
            };
            const double released = climb_to(spare, tracked ? std::max(-in.vel.z, 0.0) : 0.0), legal = climb_to(l.max_alt_above_home + in.veh.pos.z);
            double floor = -kInf;
            if (std::isfinite(in.veh.agl)) {
                const double rise = clamp(in.terrain_rate, 0.0, norm(moving));     // no slope is steeper than 45 deg
                floor = std::min(rise - allowed_speed(in.veh.agl - l.min_agl, rise + in.veh.vel.z, brake_z), climb_to(spare + 0.7 * l.min_agl));
                CHECK(up >= std::min({floor, l.max_speed_up, legal}) - eps);
                ground_active += up < floor + 1e-3;
            }
            CHECK(up <= std::max(released, floor) + eps);
            CHECK(up <= legal + eps);
            const double top = allowed_speed(l.max_alt_above_home + in.veh.pos.z, -in.veh.vel.z, brake_z);
            CHECK(up <= std::max({top, floor, -l.max_speed_down}) + eps);
            ceiling_active += up > top - 1e-3;
            const bool above_them = (tracked || in.status == DR_TRACK_SEARCHING) && aside < circle;
            if (above_them) CHECK(up >= std::min(top, 0.0) - eps);      // never down on to the person
            inside += above_them;

            if (step > 0) {
                if (!(c.limit_flags & (DR_LIM_MIN_DISTANCE | DR_LIM_GEOFENCE))) CHECK(norm(v - last) <= l.max_accel * dt + eps);
                if (!above_them && !(c.limit_flags & (DR_LIM_HEIGHT | DR_LIM_CEILING | DR_LIM_GROUND))) CHECK(std::fabs(up - last_up) <= l.max_accel_z * dt + 0.1);     // a ceiling that takes no more than that is not worth a flag
            }
            last = v;
            last_up = up;
            // Next state: roughly what the command does, with disturbances.
            in.veh.vel = {0.8 * in.veh.vel.x + 0.2 * v.x + rng.gauss(0.3), 0.8 * in.veh.vel.y + 0.2 * v.y + rng.gauss(0.3), 0.8 * in.veh.vel.z - 0.2 * up + rng.gauss(0.1)};
            in.veh.pos = in.veh.pos + dt * in.veh.vel;
            in.pos = in.pos + dt * in.vel;
            in.vel = in.vel + Vec3{rng.gauss(0.2), rng.gauss(0.2), 0};
        }
    }
    MESSAGE(steps << " steps; at the limit: keep-out " << keep_out_active << ", geofence " << fence_active << ", ceiling " << ceiling_active << ", ground "
                  << ground_active << "; geofence given up for the keep-out " << given_up << "; inside the person's circle " << inside);
    CHECK(inside > 1000);
    CHECK(keep_out_active > 1000);
    CHECK(fence_active > 1000);
    CHECK(ceiling_active > 1000);
    CHECK(ground_active > 1000);
}

// --------------------------------------------------------------------------------------------- closed loop

static double azimuth_of(const Loop& l) { return std::atan2(l.pos.y - l.people[0].pos.y, l.pos.x - l.people[0].pos.x); }

TEST_CASE("beside the person it does not go down where the error of their place may hide that they are below") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const dr_config cfg = open_field(vehicle);
        const double circle = cfg.limits.min_distance;
        for (double sigma : {0.0, 0.05, 0.1, 0.5}) {        // of the radius
            for (double d : {0.9, 1.02, 1.07, 1.15}) {
                CAPTURE(sigma);
                CAPTURE(d);
                Flyer planner(station(DR_AZ_FREE, 2 * circle, cfg.limits.min_height, kNaN));
                PlanInput in{};
                in.status = DR_TRACK_TRACKING, in.speed_share = 1, in.have_vehicle = in.have_camera = true;
                in.veh = {0, {-d * circle, 0, -4}, {0, 0, 0}, 0, 0, 0, kNaN, 1, 1};
                in.cam.pos = in.veh.pos, in.cam.set_axes();
                in.body_height = 1.75;
                in.pos_var[0] = in.pos_var[2] = sigma * sigma * circle * circle;
                double up = 0;
                for (int i = 0; i < 10; ++i) up = -planner.step(in, cfg, 0.05 * i, 0.05).vel.z;
                CHECK((up < -0.1) == (d > 1 + std::min(sigma, 0.1)));
                CHECK((up == 0) == (d <= 1 + std::min(sigma, 0.1)));
            }
        }
    }
}

TEST_CASE("the vehicle reaches its station without coming too close") {
    Rng rng(22);
    for (int run = 0; run < 40; ++run) {
        const double d0 = rng.uniform(3.5, 11), h0 = rng.uniform(1.2, 6), a0 = rng.uniform(-kPi, kPi);
        Loop l({d0 * std::cos(a0), d0 * std::sin(a0), -h0});
        l.noise = 0.01;
        l.add({{0, 0, 0}});
        l.face(0);
        REQUIRE(l.lock(0));
        const double d = rng.uniform(3.6, 11), h = rng.uniform(1.2, 7), a = rng.uniform(-kPi, kPi);
        l.set_shot(station(DR_AZ_WORLD, d, h, a));
        double least = 1e9;
        for (int i = 0; i < 4500; ++i) { l.tick(); least = std::min(least, l.distance()); }
        INFO("from ", d0, " ", h0, " ", a0, " to ", d, " ", h, " ", a);
        CHECK(l.distance() == doctest::Approx(d).epsilon(0.08));
        CHECK(-l.pos.z == doctest::Approx(h).epsilon(0.1));
        CHECK(std::fabs(wrap(azimuth_of(l) - a)) < 0.12);
        CHECK(least > 0.97 * l.cfg.limits.min_distance);
        CHECK(std::fabs(l.cmd.pred_xn) < 0.05);
        CHECK(std::fabs(l.cmd.pred_yn) < 0.05);
    }
}

TEST_CASE("follow from behind, and at the frame position that was asked for") {
    Loop l({-5, 0, -2.5});
    l.noise = 0.01;
    l.add({{0, 0, 0}, {1.4, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    dr_shot s = station(DR_AZ_COURSE, 5.5, 2.5, kPi);
    s.frame_x = 0.3, s.frame_y = 0.1;
    l.set_shot(s);
    l.run(25);
    CHECK(l.pos.x < l.people[0].pos.x - 4);
    CHECK(std::fabs(l.pos.y - l.people[0].pos.y) < 0.8);
    const dr_detection d = look({l.pos, l.yaw, l.el}, l.people[0]);
    CHECK(0.5 * (d.xn_min + d.xn_max) == doctest::Approx(0.3).epsilon(0.1));
    CHECK(0.5 * (d.yn_min + d.yn_max) == doctest::Approx(0.1).epsilon(0.5));
    CHECK(l.cmd.pred_xn == doctest::Approx(0.3).epsilon(0.1));
}

TEST_CASE("orbit and dronie follow their rates") {
    Loop l({-5, 0, -2.5});
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    dr_shot s = station(DR_AZ_WORLD, 5, 2.5, kNaN);
    s.azimuth_rate = 0.25;
    l.set_shot(s);
    l.run(4);
    double angle = 0, last = azimuth_of(l);
    for (int i = 0; i < 2000; ++i) {
        l.tick();
        angle += wrap(azimuth_of(l) - last);
        last = azimuth_of(l);
        CHECK(std::fabs(l.distance() - 5) < 0.4);
    }
    CHECK(angle == doctest::Approx(0.25 * 20).epsilon(0.03));

    dr_shot pull = station(DR_AZ_FREE, kNaN, kNaN, kNaN);
    pull.distance_rate = 0.7, pull.height_rate = 0.4, pull.duration = 6;
    const double d0 = l.distance(), h0 = -l.pos.z;
    l.set_shot(pull);
    l.run(16);
    CHECK(l.distance() == doctest::Approx(d0 + 4.2).epsilon(0.05));
    CHECK(-l.pos.z == doctest::Approx(h0 + 2.4).epsilon(0.08));
}

TEST_CASE("a tripod holds its place but keeps its distance") {
    Loop l({0, 0, -2});
    l.add({{12, 0, 0}, {0, 0.8, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.set_shot(tripod());
    l.run(6);
    CHECK(norm(l.pos - Vec3{0, 0, -2}) < 0.05);
    CHECK(std::fabs(l.cmd.pred_xn) < 0.05);
    const Vec3 d = l.pos - l.people[0].pos;
    l.people[0].vel = (1.2 / std::hypot(d.x, d.y)) * Vec3{d.x, d.y, 0};    // walks straight at the drone
    double least = 1e9;
    for (int i = 0; i < 2500; ++i) { l.tick(); least = std::min(least, l.distance()); }
    CHECK(least > 0.95 * l.cfg.limits.min_distance);
    CHECK(norm(l.pos) > 5);
}

TEST_CASE("no subject, no motion; the camera sweeps around the last bearing") {
    Loop l({-6, 0, -2.5});
    l.add({{0, 0, 0}, {1.4, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.set_shot(station(DR_AZ_COURSE, 6, 2.5, kPi));
    l.run(8);
    CHECK(norm(l.vel) > 1);
    l.hidden[0] = true;
    l.run(l.cfg.coast_time + 2.5);
    CHECK(norm(l.vel) < 0.1);
    double least = 1e9, most = -1e9;
    for (int i = 0; i < 600; ++i) { l.tick(); least = std::min(least, l.yaw); most = std::max(most, l.yaw); CHECK(norm(l.vel) < 0.1); }
    CHECK(most == doctest::Approx(deg(30)).epsilon(0.15));
    CHECK(least == doctest::Approx(-deg(30)).epsilon(0.15));
    l.run(5);
    CHECK(l.subject.status == DR_TRACK_LOST);
    CHECK(l.cmd.yaw_rate == 0);
}

TEST_CASE("commands are only valid when the autopilot accepts them") {
    Loop l({-6, 0, -2.5});
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(1);
    CHECK(l.cmd.valid == 1);
    l.guided = 0;
    l.run(0.1);
    CHECK(l.cmd.valid == 0);
    CHECK(norm(l.cmd.vel) == 0);
    l.guided = 1, l.armed = 0;
    l.run(0.1);
    CHECK(l.cmd.valid == 0);
    l.armed = 1;
    l.run(0.1);
    CHECK(l.cmd.valid == 1);
    CHECK(dr_core_step(l.core, l.t + 0.4).valid == 1);
    CHECK(dr_core_step(l.core, l.t + 0.6).valid == 0);  // telemetry is too old
}

TEST_CASE("taking over from manual flight starts at the measured velocity") {
    Loop l({-20, 0, -6}, DR_VEHICLE_L);
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.set_shot(station(DR_AZ_FREE, 20, 6, kNaN));
    l.guided = 0;
    l.run(1);
    l.vel = {0, 6, 0};
    l.guided = 1;
    for (int i = 0; i < 5; ++i) l.tick();
    CHECK(l.cmd.valid == 1);
    CHECK(l.cmd.vel.y > 4.5);
}

TEST_CASE("the cradle trim removes a servo offset") {
    Loop l({-6, 0, -2.5});
    l.add({{0, 0, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    for (int i = 0; i < 1500; ++i) {
        l.tick();
        l.el += (l.cmd.cam_elevation + 0.05 - l.el) * 0.2;  // the servo stops 3 deg too high
    }
    const dr_detection d = look({l.pos, l.yaw, l.el}, l.people[0]);
    CHECK(std::fabs(0.5 * (d.yn_min + d.yn_max)) < 0.02);
}

TEST_CASE("without a target the cradle does not creep, and it starts from where somebody else has turned it") {
    Loop l({-6, 0, 0});
    l.armed = 0;
    l.add({{0, 0, 0}});
    l.el = 0.1;
    l.telemetry();
    const auto stand = [&](double seconds, bool obeys) {
        for (int i = 0; i < seconds * 20; ++i) {
            l.t += 0.05;
            l.telemetry();
            l.cmd = dr_core_step(l.core, l.t);
            if (obeys) l.el = l.cmd.cam_elevation + 0.03;       // the servo stops 2 deg too high
        }
    };
    stand(20, true);
    CHECK(l.el == doctest::Approx(0.13).epsilon(0.001));
    l.el = -0.4;
    stand(5, false);
    l.el = 0.3;                                                 // by the app, before the user taps on himself
    stand(0.1, false);
    REQUIRE(l.lock(0));
    l.t += 0.05;
    l.telemetry();
    CHECK(dr_core_step(l.core, l.t).cam_elevation == doctest::Approx(0.3).epsilon(0.2));
}

TEST_CASE("a shot from above stands off as far as the cradle's travel asks for") {
    // The shot "from above" of the app; `lean` is nose up, with the wind from behind the drone.
    const auto distance = [](int vehicle, double lowest, double lean, double frame_y) {
        const bool small = vehicle == DR_VEHICLE_S;
        dr_config cfg = open_field(vehicle);
        cfg.limits.cam_elevation_min = lowest;
        dr_shot shot = station(DR_AZ_FREE, small ? 3.6 : 9.0, small ? 7.5 : 30.0, kNaN);
        shot.frame_y = frame_y;
        Flyer p(shot);
        PlanInput in{};
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        in.status = DR_TRACK_TRACKING;
        in.veh.armed = in.veh.guided = 1;
        in.veh.agl = kNaN;
        in.veh.pitch = lean;
        in.veh.pos = {small ? -5.0 : -13.0, 0, small ? -2.4 : -6.0};
        in.body_height = 1.75;
        dr_command c{};
        for (int i = 0; i < 1600; ++i) {
            c = p.step(in, cfg, 0.05 * i, 0.05);
            in.veh.vel = c.vel;
            in.veh.pos = in.veh.pos + 0.05 * c.vel;
            in.cam.pos = in.veh.pos;
            in.cam.el += 0.4 * (c.cam_elevation - in.cam.el);
            in.cam.set_axes();
        }
        const double far = -in.veh.pos.x, down = std::atan2(-in.veh.pos.z - 0.5 * in.body_height, far);
        CHECK(-in.veh.pos.z == doctest::Approx(shot.height).epsilon(0.01));
        // The camera can point where the shot wants it: nothing is left to the edge of the picture.
        CHECK(cradle_tilt(0, lean, -down + std::atan(frame_y)) > lowest - deg(0.5));
        CHECK(((c.limit_flags & DR_LIM_CAM_RANGE) != 0) == (far > shot.distance + 0.1));
        return far;
    };
    CHECK(dr_vehicle_config(DR_VEHICLE_S).limits.cam_elevation_min == doctest::Approx(deg(-70)));
    CHECK(dr_vehicle_config(DR_VEHICLE_L).limits.cam_elevation_min == doctest::Approx(deg(-70)));
    CHECK(dr_vehicle_config(DR_VEHICLE_S).limits.cam_elevation_max == doctest::Approx(deg(50)));
    CHECK(dr_vehicle_config(DR_VEHICLE_L).limits.cam_elevation_max == doctest::Approx(deg(50)));
    for (double travel : {70.0, 80.0, 90.0}) {
        const auto needed = [&](double above, double lean) { return above / std::tan(deg(std::min(travel - lean, 89.9))); };
        for (double lean : {-10.0, 0.0, 15.0, 30.0}) {
            INFO("travel ", travel, " lean ", lean);
            CHECK(distance(DR_VEHICLE_L, deg(-travel), deg(lean), 0) == doctest::Approx(std::max(9.0, needed(29.125, lean))).epsilon(0.01));
            if (lean < 20) CHECK(distance(DR_VEHICLE_S, deg(-travel), deg(lean), 0) == doctest::Approx(std::max(3.6, needed(6.625, lean))).epsilon(0.01));
        }
    }
    // A person who is to be higher in the picture asks for more travel, one lower in it for less.
    CHECK(distance(DR_VEHICLE_L, deg(-70), 0, -0.1) == doctest::Approx(29.125 / std::tan(deg(70) - std::atan(0.1))).epsilon(0.01));
    CHECK(distance(DR_VEHICLE_L, deg(-70), deg(15), 0.1) == doctest::Approx(29.125 / std::tan(deg(55) + std::atan(0.1))).epsilon(0.01));
}

TEST_CASE("the distance grows with the speed of the subject and in strong wind from behind the drone") {
    dr_config cfg = open_field(DR_VEHICLE_S);
    const auto pull_back = [&](double speed, double lean) {
        Flyer p(station(DR_AZ_FREE, 4, 2, kNaN));
        PlanInput in{};
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        in.status = DR_TRACK_TRACKING;
        in.veh.armed = in.veh.guided = 1;
        in.veh.agl = kNaN;
        in.veh.pitch = lean;                    // nose up: leans backwards, away from the subject
        in.veh.vel = {speed, 0, 0};
        in.pos = {4, 0, 2}, in.vel = {speed, 0, 0};
        in.body_height = 1.75;
        dr_command c{};
        for (int i = 0; i < 400; ++i) c = p.step(in, cfg, 0.05 * i, 0.05);
        return speed - c.vel.x;                 // how fast it opens the distance
    };
    CHECK(pull_back(0, 0) < 0.05);
    CHECK(pull_back(2.5, 0) > 0.8);
    CHECK(pull_back(0, deg(20)) < 0.05);
    CHECK(pull_back(0, deg(36)) > 0.8);
    CHECK(pull_back(0, deg(-36)) < 0.05);       // the wind pushes it away from the subject
}
