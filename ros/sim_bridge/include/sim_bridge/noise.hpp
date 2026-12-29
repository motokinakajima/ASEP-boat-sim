#pragma once

#include <cmath>
#include <random>

namespace sim_bridge {

    // An error that wanders slowly around zero.
    // sigma: how large it typically is, tau: how many seconds it takes to forget its old value.
    // White noise is averaged away by the EKF. This is not, which is what makes GPS drift matter.
    class Drift {
    public:
        Drift(double sigma, double tau) : sigma_(sigma), tau_(tau) {}

        double step(double dt, std::mt19937& rng) {
            if (sigma_ <= 0.0) return 0.0;
            std::normal_distribution<double> unit(0.0, 1.0);
            if (first_) {
                value_ = sigma_ * unit(rng);
                first_ = false;
                return value_;
            }
            const double keep = std::exp(-dt / tau_);
            value_ = keep * value_ + sigma_ * std::sqrt(1.0 - keep * keep) * unit(rng);
            return value_;
        }
    private:
        double sigma_;
        double tau_;
        double value_ = 0.0;
        bool first_ = true;
    };

    inline double white(double sigma, std::mt19937& rng) {
        if (sigma <= 0.0) return 0.0;
        return std::normal_distribution<double>(0.0, sigma)(rng);
    }

    // Fires at a fixed rate, driven by the simulation time that is passed in.
    class Schedule {
    public:
        Schedule(double period, double offset = 0.0) : period_(period), next_(offset) {}

        bool due(double t) {
            if (period_ <= 0.0 || t + 1e-9 < next_) return false;
            while (next_ <= t + 1e-9) next_ += period_;
            return true;
        }
    private:
        double period_;
        double next_;
    };
}
