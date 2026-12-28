// The circle around everybody in the picture, not only around the subject: not into it, never down inside it, slowly out of it.
#include "doctest.h"
#include "planner.hpp"
#include "rig.hpp"
#include "tracker.hpp"

using namespace dragon;

namespace {

const char* const kNames[] = {"Dragon-S", "Dragon-L"};

double speed_towards(const Loop& f, size_t i) {
    const Vec3 to = f.people[i].pos - f.pos;
    return (f.vel.x * to.x + f.vel.y * to.y) / std::max(std::hypot(to.x, to.y), 0.05);
}

// What a flight has done beside the people from `first` on.
struct Beside {
    size_t first;
    double nearest = kInf;      // m to anybody, seen from above
    double towards = 0;         // m/s, fastest towards somebody whose circle (the radius in the plan, without any allowance) it is in ...
    double down = 0;            // ... and fastest down in there
    double most = 0;            // m/s, fastest at all in there
    explicit Beside(size_t from) : first(from) {}
    void look(const Loop& f) {
        for (size_t i = first; i < f.people.size(); ++i) {
            const double d = f.distance(static_cast<int>(i));
            nearest = std::min(nearest, d);
            if (d >= f.cfg.limits.min_distance) continue;
            towards = std::max(towards, speed_towards(f, i) - 0.0);
            down = std::max(down, f.vel.z);
            most = std::max(most, std::hypot(f.vel.x, f.vel.y));
        }
    }
    void run(Loop& f, double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 100 + 0.5); ++i) f.tick(), look(f);
    }
};

}  // namespace

TEST_CASE("beside other people every limit holds for random states") {
    Rng rng(77);
    long steps = 0, inside = 0, limited = 0, crowded = 0;
    for (int run = 0; run < 6000; ++run) {
        dr_config cfg = open_field(rng.below(2));
        dr_limits& l = cfg.limits;
        const int number = 1 + rng.below(6);
        Bystander others[kMaxOthers]{};
        PlanInput in{};
        in.speed_share = 1, in.have_vehicle = in.have_camera = true;
        in.veh.pos = {rng.uniform(-10, 10), rng.uniform(-10, 10), -rng.uniform(1, 20)};
        in.veh.vel = {rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-1, 1)};
        in.veh.armed = in.veh.guided = 1, in.veh.agl = kNaN;
        in.body_height = 1.75;
        in.status = rng.below(3) ? DR_TRACK_TRACKING : rng.below(5);
        in.pos = {in.veh.pos.x + rng.uniform(-3, 3) * l.min_distance, in.veh.pos.y + rng.uniform(-3, 3) * l.min_distance, 0};
        in.vel = {rng.uniform(-2, 2), rng.uniform(-2, 2), 0};
        in.pos_var[0] = in.pos_var[2] = 0.04;
        in.others = others, in.other_count = number;
        for (int i = 0; i < number; ++i) {
            const double a = rng.uniform(-kPi, kPi), d = rng.uniform(0.05, 3) * l.min_distance, sx = rng.uniform(0.02, 1), sy = rng.uniform(0.02, 1);
            others[i] = {{in.veh.pos.x + d * std::cos(a), in.veh.pos.y + d * std::sin(a)}, {rng.uniform(-2, 2), rng.uniform(-2, 2)},
                         {sx * sx, rng.uniform(-0.9, 0.9) * sx * sy, sy * sy}, rng.uniform(0, 0.15) * d, rng.below(4) > 0};
        }
        Station shot;
        shot.set(0, rng.below(4) ? station(DR_AZ_FREE, rng.uniform(1.15, 4) * l.min_distance, rng.uniform(l.min_height, 20), kNaN) : tripod());
        ObstacleMap map;
        Planner planner;
        for (int step = 0; step < 6; ++step, ++steps) {
            const double t = 0.05 * step;
            in.veh.t = t, in.cam.pos = in.veh.pos, in.cam.az = rng.uniform(-kPi, kPi), in.cam.el = -0.3;
            in.cam.set_axes();
            Task task;
            task.move = Task::kStation, task.station = &shot;
            const dr_command c = planner.step(in, task, map, cfg, t, 0.05);
            REQUIRE(c.valid == 1);
            const Vec2 v{c.vel.x, c.vel.y}, here{in.veh.pos.x, in.veh.pos.y}, moving{in.veh.vel.x, in.veh.vel.y};
            CHECK(norm(v) <= l.max_speed_xy * (1 + 1e-6));
            bool in_a_circle = false;
            for (int i = 0; i < number; ++i) {
                const Bystander& p = others[i];
                const Vec2 rel = here - p.pos;
                const double d = norm(rel);
                if (d <= 0.3) { in_a_circle = true; continue; }      // right above them any way out is as good as another
                const Vec2 out = (1 / d) * rel;
                const double sigma = std::sqrt(sq(out.x) * p.var[0] + 2 * out.x * out.y * p.var[1] + sq(out.y) * p.var[2]);
                const double circle = l.min_distance + std::min(sigma, 0.1 * l.min_distance) + p.error;
                const double away = dot(out, p.vel), ahead = std::max(-away, 0.0);
                const double room = d - circle - 1.5 * ahead - ahead * ahead / (2 * l.max_accel) - 0.4 * std::max(away - dot(out, moving), 0.0);
                const double need = away - std::max(braking_speed(room, cfg.pos_gain, 0.6 * l.max_accel), -1.0);
                CHECK(dot(out, v) >= std::min(need, 0.0) - 1e-6);       // whatever else asks for something: it can always stand still
                if (d < circle) CHECK(dot(out, v) >= -1e-6);            // also when they seem to walk away
                limited += need > -l.max_speed_xy && dot(out, v) < need + 1e-3;
                in_a_circle |= d < circle;
            }
            if (in_a_circle) CHECK(-c.vel.z >= -1e-9);                  // never down beside anybody
            inside += in_a_circle;
            crowded += number > 2;
            in.veh.vel = {0.8 * in.veh.vel.x + 0.2 * v.x + rng.gauss(0.2), 0.8 * in.veh.vel.y + 0.2 * v.y + rng.gauss(0.2), 0.8 * in.veh.vel.z + 0.2 * c.vel.z};
            in.veh.pos = in.veh.pos + 0.05 * in.veh.vel;
            in.pos = in.pos + 0.05 * in.vel;
            for (int i = 0; i < number; ++i) others[i].pos = others[i].pos + 0.05 * others[i].vel;
        }
    }
    MESSAGE(steps << " steps, " << inside << " inside somebody's circle, " << limited << " at its limit, " << crowded << " with three or more people");
    CHECK(inside > 5000);
    CHECK(limited > 1000);
}

// ------------------------------------------------------------------------------------- limits that work against each other

TEST_CASE("out from between two obstacles it goes at 0.5 m/s at most, and no faster because somebody stands in its way") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (bool careful : {false, true}) {
            double alone = 0;
            for (bool with : {false, true}) {
                INFO(kNames[vehicle], careful ? ", careful" : ", open field", with ? ", somebody stands in front of it" : "");
                dr_config cfg = open_field(vehicle);
                cfg.careful = careful;
                const double m = cfg.limits.min_distance, inner = cfg.vehicle_radius + 0.6 * cfg.obstacle_margin + 0.15;
                PlanInput in{};
                in.speed_share = 1, in.have_vehicle = in.have_camera = true;
                in.veh.pos = {20, 0, -4}, in.veh.armed = in.veh.guided = 1, in.veh.agl = kNaN;
                in.body_height = 1.75, in.status = DR_TRACK_TRACKING;
                in.pos = {20 - 3 * m, 0, 0}, in.pos_var[0] = in.pos_var[2] = 0.04;       // the person to film stands far behind it
                in.cam.pos = in.veh.pos, in.cam.az = kPi, in.cam.el = -0.3;
                in.cam.set_axes();
                const Bystander ahead{{20 + 0.6 * m, 0}, {0, 0}, {0.01, 0, 0.01}, 0.05, true};
                in.others = &ahead, in.other_count = with ? 1 : 0;
                ObstacleMap map;        // two posts on its left and right, 5 cm behind it, each 0.3 m inside the inner part of the margin
                for (int side : {-1, 1}) map.add({19.95, side * (inner - 0.3), -4}, 0.15, 0, in.veh.pos);
                for (int source = 0; source < DR_OBS_SOURCES; ++source) map.heard(source, 0);
                Station shot;
                shot.set(0, tripod());
                Task task;
                task.move = Task::kStation, task.station = &shot;
                const dr_command c = Planner().step(in, task, map, cfg, 0, 0.05);
                CHECK(c.vel.x > 0.1);
                CHECK(std::hypot(c.vel.x, c.vel.y) < 0.5 + 1e-5);
                if (with) CHECK(c.vel.x < alone + 1e-5);
                alone = c.vel.x;
            }
        }
    }
}

TEST_CASE("the limits together tell a vehicle that hovers to fly no faster than the one that asks for most, or than twice what somebody asks for") {
    Rng rng(78);
    long moves = 0, both = 0;
    for (int run = 0; run < 40000; ++run) {
        dr_config cfg = open_field(rng.below(2));
        dr_limits& l = cfg.limits;
        const double margin = cfg.vehicle_radius + cfg.obstacle_margin, brake = 0.6 * l.max_accel;
        const bool fence = rng.below(4) == 0;
        if (fence) l.max_radius_from_home = 20;
        const auto around = [&](Vec2 at, double far) {
            const double a = rng.uniform(-kPi, kPi), d = rng.uniform(0.1, far);
            return Vec2{at.x + d * std::cos(a), at.y + d * std::sin(a)};
        };
        PlanInput in{};
        in.speed_share = 1, in.have_vehicle = in.have_camera = true;
        in.veh.pos = {fence ? rng.uniform(18, 21) : 10, 0, -4}, in.veh.armed = in.veh.guided = 1, in.veh.agl = kNaN;
        in.cam.pos = in.veh.pos, in.cam.az = rng.uniform(-kPi, kPi), in.cam.el = -0.3;
        in.cam.set_axes();
        const Vec2 here{in.veh.pos.x, 0};
        ObstacleMap map;        // single posts, walls and corners
        for (int i = rng.below(4); i > 0; --i) {
            const Vec2 at = around(here, 1.5 * margin);
            const double along = rng.uniform(-kPi, kPi);
            for (int k = rng.below(2) * -8; k <= 0; ++k) map.add({at.x + 0.5 * k * std::cos(along), at.y + 0.5 * k * std::sin(along), -4}, 0.1, 0, in.veh.pos);
        }
        const auto asks = [&](Vec2 at, Vec2 vel, double allowance, double most) {
            const Vec2 rel = here - at;
            const double d = norm(rel);
            const Vec2 out = d > 0.3 ? (1 / d) * rel : Vec2{-std::cos(in.cam.az), -std::sin(in.cam.az)};
            const double pace = dot(out, vel), ahead = most < kInf ? std::max(-pace, 0.0) : 0.0;
            const double room = d - l.min_distance - allowance - 1.5 * ahead - ahead * ahead / (2 * l.max_accel) - 0.4 * std::max(pace, 0.0);
            return pace - std::max(braking_speed(room, cfg.pos_gain, brake), -most);
        };
        Bystander others[4];
        double most = 0, person = 0;
        in.others = others, in.other_count = rng.below(5);
        for (int i = 0; i < in.other_count; ++i) {
            others[i] = {around(here, 1.5 * l.min_distance), {rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)}, {0, 0, 0}, 0.2, true};
            most = std::max(most, asks(others[i].pos, others[i].vel, 0.2, 1.0));
        }
        in.body_height = 1.75, in.status = rng.below(2) ? DR_TRACK_TRACKING : DR_TRACK_IDLE;
        const Vec2 at = around(here, 2 * l.min_distance);
        in.pos = {at.x, at.y, 0}, in.vel = {rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5), 0};
        if (in.tracked()) person = std::max(asks(at, {in.vel.x, in.vel.y}, 0, kInf), 0.0);
        const double back = in.tracked() ? std::max(-braking_speed(l.max_radius_from_home - here.x, cfg.pos_gain, brake), 0.0) : 0.0;
        const dr_command c = Planner().step(in, Task{}, map, cfg, 0, 0.05);
        const double v = std::hypot(c.vel.x, c.vel.y);
        CHECK(v < std::max({0.5, most, 2 * person, fence ? 2 * std::max(most, back) : 0.0}) + 1e-5);
        moves += v > 0.1;
        both += v > 0.1 && (c.limit_flags & DR_LIM_OBSTACLE) && (c.limit_flags & (DR_LIM_BYSTANDER | DR_LIM_MIN_DISTANCE));
    }
    MESSAGE(moves << " of 40000 times it moves, " << both << " times between an obstacle and somebody");
    CHECK(both > 1000);
}

TEST_CASE("it goes out of other people's circles slowly, not towards the nearer one, and never comes down in there") {
    Rng rng(78);
    long moved = 0, held = 0;
    double fastest = 0;
    for (int run = 0; run < 4000; ++run) {
        const dr_config cfg = open_field(rng.below(2));
        const double r = cfg.limits.min_distance;
        const int number = 1 + rng.below(4);
        Bystander others[kMaxOthers]{};
        PlanInput in{};
        in.speed_share = 1, in.have_vehicle = in.have_camera = true, in.status = DR_TRACK_IDLE;
        in.veh.pos = {3, 4, -rng.uniform(3, 20)};
        in.veh.armed = in.veh.guided = 1, in.veh.agl = kNaN;
        in.cam.az = rng.uniform(-kPi, kPi), in.cam.el = -0.3, in.cam.pos = in.veh.pos;
        in.cam.set_axes();
        in.others = others, in.other_count = number;
        double most = 0, nearest = kInf;
        for (int i = 0; i < number; ++i) {
            const double a = rng.uniform(-kPi, kPi), d = rng.uniform(0.35, 1.3 * r), walks = rng.below(2) * rng.uniform(0, 1.5);
            others[i] = {{3 + d * std::cos(a), 4 + d * std::sin(a)}, {-walks * std::cos(a), -walks * std::sin(a)}, {0.01, 0, 0.01}, 0.1 * d, rng.below(4) > 0};
            nearest = std::min(nearest, d);
            if (others[i].seen) most = std::max(most, walks + 1.0);
        }
        // It is asked to go down, too.
        Task task;
        task.move = Task::kPoint, task.velocity = {0, 0, 0.5}, task.goal = {3, 4, 0}, task.via = {3, 4};
        ObstacleMap map;
        Planner planner;
        dr_command c{};
        for (int step = 0; step < 20; ++step) c = planner.step(in, task, map, cfg, 0.05 * step, 0.05);
        const double v = std::hypot(c.vel.x, c.vel.y);
        CHECK(v <= most + 1e-6);
        bool inside = false, asks = false;
        for (int i = 0; i < number; ++i) {
            const Vec2 rel = Vec2{3, 4} - others[i].pos;
            const double d = norm(rel), circle = r + 0.1 + others[i].error;
            if (d < circle) CHECK(dot(rel, Vec2{c.vel.x, c.vel.y}) >= -1e-6);
            inside |= d < circle, asks |= d < circle - 0.1 && others[i].seen;
        }
        if (inside) CHECK(c.vel.z <= 0);
        if (inside) CHECK((c.limit_flags & DR_LIM_BYSTANDER) != 0);
        if (number == 1 && asks) CHECK(v > 0.05);       // nothing keeps it from giving way
        moved += v > 0.05, held += inside && v <= 0.05;
        fastest = std::max(fastest, v);
    }
    MESSAGE("gave way " << moved << " times, held its place among them " << held << " times; fastest " << fastest << " m/s");
    CHECK(moved > 1000);
    CHECK(held > 100);
}

TEST_CASE("somebody who stands in the way is gone round, at a distance that suits people of any height") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const double r = dr_vehicle_config(vehicle).limits.min_distance;
        for (int careful : {0, 1}) {
            for (double tall : {0.0, 1.2, 1.56, 1.75, 1.95}) {        // 0: nobody stands there
                double nearest = kInf, longest = 0;
                for (double beside : {0.05, -0.4, 1.0, 2.0}) {
                    INFO(kNames[vehicle]);
                    CAPTURE(careful);
                    CAPTURE(tall);
                    CAPTURE(beside);
                    // From five circles away to a place at 1.4, past somebody who stands half way.
                    Loop f({-6 * r, 0, large ? -6.0 : -2.5}, vehicle);
                    f.noise = 0.02;
                    if (careful) f.depth = true, f.careful(6);
                    f.add({{0, 0, 0}});
                    if (tall > 0) f.add({{-3.2 * r, beside, 0}, {0, 0, 0}, tall});
                    f.face(0);
                    REQUIRE(f.lock(0));
                    f.set_shot(station(DR_AZ_FREE, 1.4 * r, large ? 6 : 2.5, kNaN));
                    Beside s(1);
                    double there = kInf;
                    for (int i = 0; i < 90 && there == kInf; ++i) {
                        s.run(f, 1);
                        if (std::fabs(f.distance(0) - 1.4 * r) < 0.1 * r) there = f.t;
                    }
                    nearest = std::min(nearest, s.nearest), longest = std::max(longest, there);
                    CHECK(there < 90);
                    CHECK(f.seen == 0);
                    CHECK(f.count(DR_EVT_BLOCKED) == 0);
                    if (tall > 0) CHECK(s.nearest > (tall >= 1.5 ? 1.05 : 0.85) * r);
                }
                MESSAGE(std::string(kNames[vehicle]) << std::string(careful ? " careful" : "") << ", " << tall << " m tall: nearest " << nearest << " m, there after " << longest << " s at the latest");
            }
        }
    }
}

TEST_CASE("two people walk up to a drone that hovers") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double r = dr_vehicle_config(vehicle).limits.min_distance;
        for (int walled : {0, 1}) {
            INFO(kNames[vehicle]);
            CAPTURE(walled);
            Loop f({0, 0, vehicle ? -5.0 : -2.5}, vehicle);
            f.careful(6);
            f.depth = true;
            f.add({{5 * r, 0, 0}});
            for (double a : {deg(25), deg(-20)}) f.add({{2.4 * r * std::cos(a), 2.4 * r * std::sin(a), 0}, {-0.5 * std::cos(a), -0.5 * std::sin(a), 0}});
            if (walled)
                for (int k = -30; k <= 30; ++k) f.trunks.push_back({-2.2 * r / 3, 0.4 * k, 0.2, 9});
            f.face(0);
            REQUIRE(f.lock(0));
            f.set_shot(tripod());
            Beside s(1);
            s.run(f, 2 * r / 0.5);
            CHECK((f.cmd.limit_flags & DR_LIM_BYSTANDER) != 0);
            for (size_t i : {size_t{1}, size_t{2}}) f.people[i].vel = {0, 0, 0};
            s.run(f, 15);
            MESSAGE(std::string(kNames[vehicle]) << std::string(walled ? " with a wall behind it" : "") << ": nearest " << s.nearest << " m, now at " << f.pos.x << " " << f.pos.y << " " << f.pos.z
                    << ", nearest to the wall " << (walled ? f.clearance : kNaN) << " m");
            // Without a wall it backs off, no faster than 1 m/s more than they walk.  With one it stops in front of it, and they come nearer.
            CHECK(s.nearest > (walled ? 0.5 : 1.05) * r);
            CHECK(s.towards < 0.05);
            CHECK(s.down < 0.05);
            CHECK(s.most < 1.6);
            CHECK(f.clearance > f.cfg.vehicle_radius + 0.8 * f.cfg.obstacle_margin);
        }
    }
}

namespace {

// The tracker alone behind a camera that stands still 3 m up and looks north, 12 deg down.
struct Still {
    Tracker tracker;
    CameraPose cam;
    Rng rng{3};
    std::vector<Person> people;
    std::vector<bool> shown;
    double t = 0;
    int subject = -1;           // person whom it follows
    explicit Still(int vehicle) {
        tracker.configure(dr_vehicle_config(vehicle));
        cam.pos = {0, 0, -3}, cam.el = deg(-12);
        cam.set_axes();
    }
    int add(Person p) { people.push_back(p), shown.push_back(true); return static_cast<int>(people.size()) - 1; }
    std::vector<dr_detection> picture(std::vector<int>& who) {
        std::vector<dr_detection> out;
        for (size_t i = 0; i < people.size(); ++i)
            if (dr_detection d{}; shown[i] && look_framed({cam.pos, cam.az, cam.el, 0}, people[i], d)) out.push_back(noisy(d, rng, 0.01)), who.push_back(static_cast<int>(i));
        return out;
    }
    void pictures(int n) {
        for (int k = 0; k < n; ++k) {
            t += 0.05;
            for (Person& p : people) p.pos = p.pos + 0.05 * p.vel;
            std::vector<int> who;
            const std::vector<dr_detection> d = picture(who);
            const int i = tracker.frame(t, cam, 0, d.data(), static_cast<int>(d.size()));
            subject = i >= 0 ? who[static_cast<size_t>(i)] : -1;
        }
    }
    bool lock(int person) {
        std::vector<int> who;
        const std::vector<dr_detection> d = picture(who);
        for (size_t i = 0; i < who.size(); ++i)
            if (who[i] == person) return tracker.lock(t, cam, 0, d.data(), static_cast<int>(d.size()), static_cast<int>(i)) >= 0;
        return false;
    }
    int number() const { Bystander b[kMaxOthers]; return tracker.bystanders(t, b); }
    bool knows(int person, double within = 1.0) const {
        Bystander b[kMaxOthers];
        const int n = tracker.bystanders(t, b);
        const Vec3 p = people[static_cast<size_t>(person)].pos;
        return std::any_of(b, b + n, [&](const Bystander& x) { return std::hypot(x.pos.x - p.x, x.pos.y - p.y) < within; });
    }
};

}  // namespace

TEST_CASE("who is kept clear of: everybody in three pictures, for 3 s after the last one if they walked and 10 s if they stood") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (bool locked : {false, true}) {     // with nobody chosen, too
            for (double pace : {0.0, 0.8}) {
                INFO(kNames[vehicle], ", locked ", locked, ", walks ", pace);
                Still s(vehicle);
                s.add({{9, 1.5, 0}});
                s.add({{8, -2.5, 0}, {0, pace, 0}});
                s.shown[1] = false;
                s.pictures(2);
                if (locked) REQUIRE(s.lock(0));
                s.pictures(10);
                CHECK(s.number() == (locked ? 0 : 1));      // the person to film has a circle of their own
                s.shown[1] = true;
                s.pictures(2);
                CHECK_FALSE(s.knows(1));                    // may have been a slip of the detector
                s.pictures(1);
                CHECK(s.knows(1));
                s.pictures(40);
                CHECK(s.knows(1, 0.5));
                s.shown[1] = false;
                const double stays = pace > 0 ? 3 : 10;
                s.pictures(static_cast<int>(20 * (stays - 0.2)));
                CHECK(s.knows(1, 1.5));                     // and the circle has moved on with them
                s.pictures(8);
                CHECK(s.number() == (locked ? 0 : 1));
            }
        }
    }
}

TEST_CASE("everybody in the picture of the lock is known at once, and nobody after the clock has started again") {
    Still s(DR_VEHICLE_S);
    s.add({{9, 0, 0}});
    s.add({{8, -2.5, 0}});
    s.add({{12, 3, 0}});
    REQUIRE(s.lock(0));
    CHECK(s.number() == 2);
    CHECK(s.knows(1));
    CHECK(s.knows(2, 2.0));
    s.pictures(20);
    CHECK(s.subject == 0);
    CHECK(s.number() == 2);
    s.tracker.forget();
    CHECK(s.number() == 0);
}

TEST_CASE("whoever stood beside the vehicle is not forgotten for a new lock, a crowd, or somebody else who comes into the picture") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO(kNames[vehicle]);
        Still s(vehicle);
        s.add({{9, 0.5, 0}});
        s.add({{5, -2, 0}});            // stands beside the vehicle and leaves the picture after 2 s
        s.pictures(1);
        const auto leaves = [&] {
            s.pictures(40);
            CHECK(s.knows(1, 0.6));
            s.shown[1] = false;
        };
        SUBCASE("locked again without them in the picture") {
            REQUIRE(s.lock(0));
            leaves();
            s.pictures(20);
            REQUIRE(s.lock(0));
            CHECK(s.number() == 1);
            s.pictures(170);
            CHECK(s.knows(1));
            s.pictures(20);
            CHECK(s.number() == 0);
        }
        SUBCASE("locked again with them in the picture for the last time") {
            REQUIRE(s.lock(0));
            s.pictures(40);
            REQUIRE(s.lock(0));
            s.shown[1] = false;
            s.pictures(190);
            CHECK(s.knows(1));
            s.pictures(20);
            CHECK(s.number() == 0);
        }
        SUBCASE("it is they who are picked: they are no longer somebody else, and the one before them is") {
            REQUIRE(s.lock(0));
            s.pictures(40);
            REQUIRE(s.lock(1));
            CHECK(s.number() == 1);
            CHECK(s.knows(0));
            s.pictures(40);
            CHECK(s.subject == 1);
            CHECK(s.number() == 1);
            s.shown[0] = s.shown[1] = false;
            s.tracker.release();
            CHECK(s.number() == 2);     // nobody is followed any more, and both keep their circle
            s.pictures(180);
            CHECK(s.number() == 2);
            s.pictures(40);
            CHECK(s.number() == 0);
        }
        SUBCASE("more than twelve others, all of them farther away") {
            for (int i = 0; i < 20; ++i) s.add({{14.0 + 0.8 * i, (i % 2 ? 1 : -1) * (2.0 + 0.45 * i), 0}});
            REQUIRE(s.lock(0));
            leaves();
            s.pictures(190);
            CHECK(s.knows(1));
        }
        SUBCASE("somebody else comes into the picture") {
            s.add({{7, 1, 0}});
            s.shown[2] = false;
            for (const Vec3 at : {Vec3{7, 1, 0}, Vec3{7, -1.5, 0}, Vec3{6, -4, 0}, Vec3{10, -3, 0}}) {
                for (int missing : {0, 1, 4, 10, 20, 40}) {        // pictures between the two
                    CAPTURE(at.x);
                    CAPTURE(at.y);
                    CAPTURE(missing);
                    s.shown[1] = true;
                    s.pictures(1);
                    REQUIRE(s.lock(0));
                    leaves();
                    s.pictures(missing);
                    s.people[2].pos = at;
                    s.shown[2] = true;
                    s.pictures(100);
                    CHECK(s.knows(1));
                    CHECK(s.knows(2));
                    s.shown[2] = false;
                    s.pictures(230);
                    CHECK(s.number() == 0);
                }
            }
        }
    }
}

TEST_CASE("of more than twelve other people it is the nearest that are known") {
    for (bool nearest_first : {false, true}) {
        Still s(DR_VEHICLE_S);
        s.add({{7, 0, 0}});
        for (int i = 0; i < 18; ++i) {
            const int k = nearest_first ? i : 17 - i;
            const double away = 9 + 1.5 * k, a = deg(-24 + 48.0 * ((k * 7) % 18) / 17);
            s.add({{away * std::cos(a), away * std::sin(a), 0}});
        }
        s.pictures(1);
        REQUIRE(s.lock(0));
        s.pictures(40);
        CHECK(s.subject == 0);
        CHECK(s.number() == kMaxOthers);
        int known = 0;
        for (int i = 1; i < 19; ++i) {
            const double away = std::hypot(s.people[static_cast<size_t>(i)].pos.x, s.people[static_cast<size_t>(i)].pos.y);
            if (away < 9 + 1.5 * 9.5) CHECK(s.knows(i, 0.15 * away));       // the ten nearest for certain
            known += s.knows(i, 0.15 * away);
        }
        CHECK(known >= 11);
    }
}

TEST_CASE("the person to film keeps a circle while somebody else is taken for them, and so does whoever was given up") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO(kNames[vehicle]);
        Still s(vehicle);
        s.add({{9, 0, 0}});
        s.add({{9.5, 2.5, 0}});
        s.people[0].appearance = 0.8;
        s.shown[1] = false;
        s.pictures(1);
        REQUIRE(s.lock(0));
        s.pictures(60);
        // Out of sight for a second, and somebody else beside their place of whom the first comparisons say nothing.
        s.shown[0] = false;
        s.pictures(20);
        s.shown[1] = true;
        s.people[1].appearance = 0.5;
        s.pictures(6);
        REQUIRE(s.subject == 1);
        CHECK_FALSE(s.knows(1));
        s.shown[0] = true;
        s.people[0].appearance = 0.5;
        s.pictures(4);
        REQUIRE(s.subject == 1);
        CHECK(s.knows(0));
        // The next comparisons tell: the one is given up, the other one followed again.
        s.people[0].appearance = 0.8, s.people[1].appearance = 0.2;
        s.pictures(30);
        CHECK(s.subject == 0);
        CHECK(s.knows(1));
        CHECK_FALSE(s.knows(0));
    }
}

TEST_CASE("somebody beside the person does not keep the way back from ending") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double r = dr_vehicle_config(vehicle).limits.min_distance;
        for (Vec2 at : {Vec2{0, 1.0}, Vec2{-1.0, 0.3}, Vec2{-0.7 * r, 0}, Vec2{1.0, 0}}) {     // where the other one stands; the drone comes from -x
            INFO(kNames[vehicle], ", beside them at ", at.x, " ", at.y);
            Loop f({-7 * r, 0, vehicle ? -6.0 : -2.5}, vehicle);
            f.noise = 0.02;
            f.add({{0, 0, 0}});
            f.add({{at.x, at.y, 0}});
            f.face(0);
            REQUIRE(f.lock(0));
            f.set_shot(tripod());
            f.run(1);
            dr_core_set_mode(f.core, DR_MODE_RETURN);
            Beside s(0);
            for (int i = 0; i < 60 && !f.count(DR_EVT_ARRIVED); ++i) s.run(f, 1);
            CHECK(f.count(DR_EVT_ARRIVED) == 1);
            CHECK(f.count(DR_EVT_RETURN_FAILED) == 0);
            s.run(f, 5);
            CHECK(s.nearest > 0.95 * r);
            CHECK(s.down < 0.05);
            CHECK(s.towards < 0.05);
        }
    }
}

TEST_CASE("a way-point above somebody who stands there is passed over") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double r = dr_vehicle_config(vehicle).limits.min_distance, up = vehicle ? 6.0 : 2.5;
        for (int careful : {0, 1}) {
            INFO(kNames[vehicle], ", careful ", careful);
            Loop f({0, 0, -up}, vehicle);
            f.noise = 0.02;
            if (careful) f.depth = true, f.careful(6);
            f.add({{5 * r, 5 * r, 0}});
            f.add({{4 * r, 0.3, 0}});
            f.face(0);
            REQUIRE(f.lock(0));
            f.set_shot(tripod());
            f.run(1);
            const std::vector<Vec3> way{{2 * r, 0, -up}, {4 * r, 0, -up}, {7 * r, 0, -up}};
            dr_plan_item i{};
            i.kind = DR_ITEM_PATH, i.tag = 1, i.path_count = 3, i.speed = 1.5, i.path_frame = DR_PATH_WORLD, i.aim = DR_AIM_AHEAD;
            REQUIRE(dr_core_set_plan(f.core, &i, 1, way.data(), 3) == 0);
            dr_core_plan_start(f.core, f.t);
            Beside s(1);
            for (int k = 0; k < 120 && !f.count(DR_EVT_PLAN_DONE); ++k) s.run(f, 1);
            MESSAGE(std::string(kNames[vehicle]) << std::string(careful ? " careful" : "") << ": through after " << f.t << " s, nearest " << s.nearest << " m");
            CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
            CHECK(std::hypot(f.pos.x - 7 * r, f.pos.y) < 1.5);
            CHECK(s.nearest > 1.0 * r);
            CHECK(s.down < 0.05);
        }
    }
}
