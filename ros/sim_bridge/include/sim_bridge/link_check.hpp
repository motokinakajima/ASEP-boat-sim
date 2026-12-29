#pragma once

#include <boat_defs/boat_defs.h>

#include <algorithm>
#include <array>
#include <string>

namespace sim_bridge {

    // A link to Gazebo can stay dead for a whole run without any error (README, つながりの確認).
    // So before the autonomy starts every link has to show that it works, and LoRa has to keep showing it.
    //
    //   motors: each one pushes for a moment, far too weakly to matter, and the boat must turn the right way.
    //   LoRa:   packets must arrive from both of the other boats, and must never stop for long.
    class LinkCheck {
    public:
        // push_turns: the turning rate [rad/s] that one push should cause.
        // lora_period_s: 0 means that nobody sends, so there is nothing to check.
        LinkCheck(uint8_t my_id, double push_turns, double lora_period_s)
            : my_id_(my_id), push_turns_(push_turns), quiet_s_(lora_period_s > 0.0 ? std::max(5.0, 10.0 * lora_period_s) : 0.0) {}

        struct Thrust { double port = 0.0, starboard = 0.0; };

        bool pushing() const { return !starboard_.done; }

        // Call at every step while pushing(). Returns the thrust [N] for now.
        Thrust step(double t, double turning_rate) {
            return {push(port_, t, -turning_rate), push(starboard_, t, turning_rate)};      // the port motor turns the boat to the right
        }

        // Call for every packet that comes through Gazebo, before any loss that we add ourselves.
        void heard(uint8_t from, double t) {
            ++packets_[from];
            last_[from] = t;
        }

        // Everything has worked at least once.
        bool passed() const {
            return !pushing() && port_.answered && starboard_.answered
                && (quiet_s_ <= 0.0 || (packets_[other(0)] >= ENOUGH && packets_[other(1)] >= ENOUGH));
        }

        // What is broken, or "" if nothing is known to be.
        std::string problem(double t) const {
            std::string out;
            const auto add = [&out](const std::string& text) { out += (out.empty() ? "" : " and ") + text; };
            if (!pushing()) {
                if (!port_.answered && !starboard_.answered) add("neither motor works");
                else if (!port_.answered) add("the port motor does not work");
                else if (!starboard_.answered) add("the starboard motor does not work");
            }
            for (int i = 0; i < 2 && quiet_s_ > 0.0; ++i) {
                const std::string name = "boat" + std::to_string(other(i));
                if (packets_[other(i)] < ENOUGH) {
                    if (t > FIRST_PACKETS_S) add("it hears nothing from " + name);
                } else if (t - last_[other(i)] > quiet_s_) {
                    add("it stopped hearing " + name + " at " + std::to_string(static_cast<int>(last_[other(i)])) + " s");
                }
            }
            return out;
        }

    private:
        static constexpr double PUSH_N = 0.05;
        static constexpr double PUSH_S = 0.4;
        static constexpr double LATE_S = 0.2;               // a push that arrives a little late still counts
        static constexpr double FIRST_PACKETS_S = 12.0;     // the EKF needs a moment before there is a position to send
        static constexpr int ENOUGH = 5;

        struct Motor {
            double starts_at;
            double before = 0.0;        // turning rate toward the side that this motor turns to
            bool started = false, done = false, answered = false;
        };

        double push(Motor& motor, double t, double turning_rate) const {
            if (motor.done || t < motor.starts_at) return 0.0;
            if (!motor.started) {
                motor.started = true;
                motor.before = turning_rate;
            }
            if (t < motor.starts_at + PUSH_S) return PUSH_N;
            if (t >= motor.starts_at + PUSH_S + LATE_S) {
                motor.done = true;
                motor.answered = turning_rate - motor.before > 0.3 * push_turns_;
            }
            return 0.0;
        }

        uint8_t other(int i) const { return static_cast<uint8_t>((my_id_ + i) % 3 + 1); }

        uint8_t my_id_;
        double push_turns_, quiet_s_;

        // The boat bobs a little right after the start, so wait 1 s. The second push undoes the turn of the first, but must
        // not begin before the boat has stopped turning: that would look like an answer even from a dead motor.
        Motor port_{1.0}, starboard_{4.0};

        std::array<int, boat::ids::NUM_IDS> packets_{};
        std::array<double, boat::ids::NUM_IDS> last_{};
    };
}
