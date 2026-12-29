#pragma once

#include <cmath>
#include <vector>

namespace sim_bridge {

    // Same formula as scalar_source. Used only when the field is measured at the true position.
    struct GaussianField {
        std::vector<double> x, y, amp, sigma;

        double at(double px, double py) const {
            double value = 0.0;
            for (size_t i = 0; i < amp.size(); ++i) {
                const double dx = px - x[i];
                const double dy = py - y[i];
                value += amp[i] * std::exp(-(dx * dx + dy * dy) / (2.0 * sigma[i] * sigma[i]));
            }
            return value;
        }
    };
}
