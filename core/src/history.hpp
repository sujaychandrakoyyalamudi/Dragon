// Recent vehicle states and camera attitudes, looked up at the capture time of a video frame.
#pragma once

#include "math.hpp"

namespace dragon {

constexpr double kMaxExtrapolation = 0.2;  // s

template <class T, int N>
class Ring {
public:
    int size() const { return n_; }
    void clear() { n_ = 0; }
    T& newest(int back = 0) { return v_[(head_ + N - back) % N]; }
    const T& newest(int back = 0) const { return v_[(head_ + N - back) % N]; }

    // Keeps samples in time order.  A step back of more than 1 s means the caller restarted the clock.
    bool push(const T& s) {
        if (n_ > 0) {
            const double dt = s.t - newest().t;
            if (dt < -1.0) clear();
            else if (dt < 0.004) return false;
        }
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

class History {
public:
    void add_vehicle(const dr_vehicle_state& s) { vehicle_.push(s); }
    void add_camera(const dr_camera_attitude& a) { camera_.push(a); }
    void clear() { vehicle_.clear(); camera_.clear(); }
    bool has_vehicle() const { return vehicle_.size() > 0; }
    bool has_camera() const { return camera_.size() > 0; }
    const dr_vehicle_state& newest_vehicle() const { return vehicle_.newest(); }

    // Vehicle state at t.  Beyond the newest sample it moves on with constant velocity and yaw rate for at most 0.2 s.
    bool vehicle_at(double t, double max_age, dr_vehicle_state& s, double* yaw_rate = nullptr) const {
        const dr_vehicle_state *a = nullptr, *b = nullptr;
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
        for (int i = 0; i < vehicle_.size() && t0 - vehicle_.newest(i).t < 0.6; ++i) {
            const dr_vehicle_state& s = vehicle_.newest(i);
            const double t = s.t - t0, h = -s.pos.z - s.agl;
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
        return true;
    }

private:
    Ring<dr_vehicle_state, 256> vehicle_;
    Ring<dr_camera_attitude, 256> camera_;
};

}  // namespace dragon
