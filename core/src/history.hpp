// Recent vehicle states and camera attitudes, looked up at the capture time of a video frame, and what the rangefinder is worth.
#pragma once

#include <limits>

#include "math.hpp"

namespace dragon {

constexpr double kMaxExtrapolation = 0.2;  // s
constexpr double kAhead = 0.5;             // s after the last step: a later stamp is wrong

template <class T, int N>
class Ring {
public:
    int size() const { return n_; }
    void clear() { n_ = 0; }
    T& newest(int back = 0) { return v_[(head_ + N - back) % N]; }
    const T& newest(int back = 0) const { return v_[(head_ + N - back) % N]; }

    // Keeps samples in time order: a late one is ignored.  But of one that is stamped later than `latest`, and is followed by one that is not,
    // the stamp was wrong.
    bool push(const T& s, double latest) {
        for (; n_ > 0 && newest().t > latest && s.t < newest().t; --n_) head_ = (head_ + N - 1) % N;
        if (n_ > 0 && s.t - newest().t < 0.004) return false;
        head_ = (head_ + 1) % N;
        v_[head_] = s;
        n_ = std::min(n_ + 1, N);
        return true;
    }

    // Finds the pair of samples around t: result = older + w * (newer - older); w is outside 0..1 when
    // extrapolating, which is refused beyond max_extrapolation.  A single sample gives older == newer.
    bool bracket(double t, double max_extrapolation, const T*& older, const T*& newer, double& w) const {
        if (n_ == 0) return false;
        int i = 0;
        while (i + 2 < n_ && newest(i + 1).t > t) ++i;
        newer = &newest(i);
        older = &newest(std::min(i + 1, n_ - 1));
        if (t > newer->t + max_extrapolation || t < older->t - kMaxExtrapolation) return false;
        const double span = newer->t - older->t;
        w = span > 0 ? (t - older->t) / span : 1.0;
        return true;
    }

private:
    T v_[N]{};
    int head_ = 0, n_ = 0;
};

// The rangefinder may be dirty or stuck, and it sees cars, hedges and heads as well as the ground.  What really lies below gets farther away as
// the vehicle rises and nearer as it sinks: a reading that does not do that is doubted, and not used, until it does.  On a flat way nobody can
// tell, because the ground may rise as well.  So after a jump a reading is only taken for the ground when it is where the ground was before, or
// at the person's feet, or when it has changed by itself: that shows that it is alive.
class History {
public:
    // `feet`: NED z of the ground at the person's feet; NaN = nobody is known.  `latest`: see Ring::push().
    void add_vehicle(const dr_vehicle_state& s, double feet = kNone, double latest = 1e18) {
        Sample n{s, s.agl > kNoEcho && s.agl < 1e4 ? s.agl : kNone};
        n.agl = kNone;
        if (vehicle_.push(n, latest)) look_below(feet);
    }
    void add_camera(const dr_camera_attitude& a, double latest = 1e18) { camera_.push(a, latest); }
    void clear() {
        vehicle_.clear();
        camera_.clear();
        shown_ = 0;
        feet_ = kNone;
        moved_ = 0;
        loose_ = true;
        doubted_ = news_ = false;
    }
    bool has_vehicle() const { return vehicle_.size() > 0; }
    bool has_camera() const { return camera_.size() > 0; }
    const dr_vehicle_state& newest_vehicle() const { return vehicle_.newest(); }

    // What the rangefinder reads, m, be it the ground or something that stands on it.  NaN = nothing, or it is doubted.
    double below() const { return vehicle_.size() == 0 || doubted_ ? kNone : vehicle_.newest().raw; }
    // NED z of the ground below, as far as it is known; NaN when there is no reading.
    double ground() const { return std::isfinite(below()) ? std::max(shown_, vehicle_.newest().pos.z + below()) : kNone; }
    bool doubt_begins() { const bool is = news_; news_ = false; return is; }      // since the last call

    // Vehicle state at t.  Beyond the newest sample it moves on with constant velocity and yaw rate for at most 0.2 s.  Its agl is that above
    // the ground: NaN when the reading may be something else.
    bool vehicle_at(double t, double max_age, dr_vehicle_state& s, double* yaw_rate = nullptr) const {
        const Sample *a = nullptr, *b = nullptr;
        double w = 0;
        if (!vehicle_.bracket(t, max_age, a, b, w)) return false;
        const double span = b->t - a->t;
        // A pair that is too close or too far apart says nothing about the yaw rate.
        const double rate = span > 0.008 && span < 0.3 ? clamp(wrap(b->yaw - a->yaw) / span, -5, 5) : 0.0;
        if (yaw_rate) *yaw_rate = rate;
        if (w < 0 || w > 1 || a == b) {
            const dr_vehicle_state& near = w < 0 ? *a : *b;
            const double dt = clamp(t - near.t, -kMaxExtrapolation, kMaxExtrapolation);
            s = near;
            s.pos = near.pos + dt * near.vel;
            s.yaw = wrap(near.yaw + rate * dt);
        } else {
            s = *b;
            s.pos = a->pos + w * (b->pos - a->pos);
            s.vel = a->vel + w * (b->vel - a->vel);
            s.roll = a->roll + w * (b->roll - a->roll);
            s.pitch = a->pitch + w * (b->pitch - a->pitch);
            s.yaw = wrap(a->yaw + w * wrap(b->yaw - a->yaw));
        }
        s.t = t;
        return true;
    }

    // How fast the ground below the vehicle rises (m/s), from the last 0.6 s of altitude and rangefinder; 0 if unknown.
    double terrain_rate() const {
        double n = 0, st = 0, sh = 0, stt = 0, sth = 0;
        const double t0 = vehicle_.newest().t;
        for (int i = 0; !loose_ && !doubted_ && i < vehicle_.size() && t0 - vehicle_.newest(i).t < 0.6; ++i) {
            const Sample& s = vehicle_.newest(i);
            const double t = s.t - t0, h = -s.pos.z - s.raw;
            if (!std::isfinite(h)) continue;
            n += 1; st += t; sh += h; stt += t * t; sth += t * h;
        }
        const double spread = n * stt - st * st;
        return n >= 4 && spread > 0.01 * n * n ? clamp((n * sth - st * sh) / spread, -5, 5) : 0.0;
    }

    // Camera pose at t, from both buffers.
    bool pose_at(double t, double max_age, CameraPose& c) const {
        dr_vehicle_state s;
        const dr_camera_attitude *a = nullptr, *b = nullptr;
        double w = 0, yaw_rate = 0;
        if (!vehicle_at(t, max_age, s, &yaw_rate) || !camera_.bracket(t, max_age, a, b, w)) return false;
        const double span = b->t - a->t;
        w = clamp(w, 0, 1);
        c.pos = s.pos;
        c.el = a->elevation + w * (b->elevation - a->elevation);
        c.roll = a->roll + w * wrap(b->roll - a->roll);
        c.el_rate = span > 0.004 && span < 0.3 ? clamp((b->elevation - a->elevation) / span, -5, 5) : 0.0;
        const double yaw = a->yaw + w * wrap(b->yaw - a->yaw);
        c.az = std::isfinite(yaw) ? wrap(yaw) : camera_azimuth(s.roll, s.pitch, s.yaw, c.el, c.roll);
        c.az_rate = yaw_rate;
        c.set_axes();
        return true;
    }

    // Detects a jump of the autopilot's position or yaw estimate (an EKF reset, not motion) between the newest
    // sample and s.  On a jump the stored samples are moved along and the change is returned.
    bool absorb_reset(const dr_vehicle_state& s, Vec3& pivot, Vec3& shift, double& turn) {
        if (vehicle_.size() == 0) return false;
        const dr_vehicle_state& last = vehicle_.newest();
        const double dt = s.t - last.t;
        if (dt < 0.004 || dt > 0.3) return false;
        pivot = last.pos + 0.5 * dt * (last.vel + s.vel);
        shift = s.pos - pivot;
        turn = wrap(s.yaw - last.yaw);
        const double jump = norm(shift);
        if (!(jump > 1.0 && jump > 10.0 * dt)) shift = {0, 0, 0};
        if (!(std::fabs(turn) > deg(10) && std::fabs(turn) > 6.0 * dt)) turn = 0;
        if (norm(shift) == 0 && turn == 0) return false;
        for (int i = 0; i < vehicle_.size(); ++i) {
            vehicle_.newest(i).pos = vehicle_.newest(i).pos + shift;
            vehicle_.newest(i).yaw = wrap(vehicle_.newest(i).yaw + turn);
        }
        for (int i = 0; i < camera_.size(); ++i) camera_.newest(i).yaw += turn;  // NaN stays NaN
        shown_ += shift.z;
        feet_ += shift.z;
        return true;
    }

private:
    static constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kNoEcho = 0.05;      // m: the sensors begin at 0.02, and on its feet the vehicle is higher than that
    static constexpr double kEdge = 0.3, kLate = 0.1;         // m, and s of flight: the ground does not rise or fall more between two readings
    static constexpr double kShows = 0.45;       // m by which a reading that is alive changes; a leaf in the beam sways less
    static constexpr double kSame = 0.5;         // m by which the ground may be off after a jump, and still be the same
    static constexpr double kRises = 2.0;        // m that the ground may rise without any other sign of life of the reading
    static constexpr double kClimb = 0.5, kHeld = 0.5, kRecent = 5.0;    // m that the vehicle has to rise or sink for a doubt; s, age of a reading that
                                                 // the caller may repeat; s in which all that happens
    static constexpr double kFollows = 0.6, kStays = 0.4;     // of that: the reading follows, it does not
    static constexpr double kSteep = 0.8;        // m sideways per m up or down: on a flatter way the ground may rise as well

    struct Sample : dr_vehicle_state { double raw; };

    // Is there no edge between two samples that follow each other?
    static bool smooth(const Sample& before, const Sample& s) {
        return std::fabs(s.raw - before.raw + s.pos.z - before.pos.z) <= kEdge + kLate * std::hypot(s.vel.x, s.vel.y);
    }

    // What the newest reading says.
    void look_below(double feet) {
        Sample& s = vehicle_.newest();
        if (vehicle_.size() > 1 && smooth(vehicle_.newest(1), s)) moved_ += s.raw - vehicle_.newest(1).raw;
        else loose_ = true, moved_ = 0;
        if (!std::isfinite(s.raw)) return;
        const double ground = s.pos.z + s.raw;
        const auto show = [&] { shown_ = ground, feet_ = feet, moved_ = 0, loose_ = false; };
        const int follows = followed();
        if (follows < 0 && !doubted_) doubted_ = news_ = true;
        if (follows > 0 && doubted_) doubted_ = false, show();
        if (doubted_) return;
        if (std::fabs(moved_) >= kShows || std::fabs(ground - feet) <= kSame) show();
        const double off = ground - shown_;
        const bool same = std::fabs(off) <= (loose_ ? kSame : kRises);
        if (!same && !(std::fabs(off - (feet - feet_)) <= kSame)) return;     // as much higher as the person's feet are: a hillside
        if (same && !std::isfinite(feet_)) feet_ = feet - off;
        loose_ = false;
        s.agl = s.raw;
    }

    // Has the reading followed when the vehicle last rose or sank?  1 = yes, or it has moved by itself, -1 = no, 0 = nobody can tell.
    int followed() const {
        double high = -1e18, low = 1e18, most = -1e18, least = 1e18, way = 0;
        for (int i = 0; i < vehicle_.size(); ++i) {
            const Sample& s = vehicle_.newest(i);
            const double age = vehicle_.newest().t - s.t;
            if (!s.armed || age > kRecent || (i > 0 && !smooth(s, vehicle_.newest(i - 1)))) return 0;
            most = std::max(most, s.raw), least = std::min(least, s.raw);
            if (age >= kHeld) {
                high = std::max(high, -s.pos.z), low = std::min(low, -s.pos.z);
                way += std::hypot(vehicle_.newest(i - 1).pos.x - s.pos.x, vehicle_.newest(i - 1).pos.y - s.pos.y);
            }
            const double climb = std::max(high - low, 0.0), moved = most - least;
            if (moved > std::max(kFollows * climb, kShows)) return 1;
            if (moved < kStays * climb && climb >= (way < kSteep * climb ? kClimb : loose_ ? 2 * kClimb : 1e18)) return -1;
        }
        return 0;
    }

    Ring<Sample, 256> vehicle_;
    Ring<dr_camera_attitude, 256> camera_;
    double shown_ = 0;           // NED z of the ground when the reading was last seen to be alive; at first that at home
    double feet_ = kNone;        // that at the person's feet then
    double moved_ = 0;           // m by which the reading has changed since then or since it jumped
    bool loose_ = true;          // it has jumped, and shown nothing since
    bool doubted_ = false, news_ = false;
};

}  // namespace dragon
