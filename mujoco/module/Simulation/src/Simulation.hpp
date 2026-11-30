#ifndef K1SIM_MODULE_SIMULATION_HPP
#define K1SIM_MODULE_SIMULATION_HPP

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <nuclear>
#include <string>

#include "module/Simulation/src/Jersey.hpp"
#include "module/Simulation/src/SimCore.hpp"
#include "shared/message/SimMessages.hpp"

namespace k1sim::module {

    // Thin NUClear wrapper around SimCore: loads config, loads the model, emits SimHandles once
    // (Startup) and SimStateUpdate at 50 Hz (from the physics thread), starts the physics thread
    // immediately with the PD-to-ready fallback engaged, and attaches the
    // per-robot Locomotion controllers under the physics lock. RobotStatesUpdate
    // carries all sensors; SimStateUpdate remains the main-robot viewer/log feed.
    class Simulation : public NUClear::Reactor {
    public:
        explicit Simulation(std::unique_ptr<NUClear::Environment> environment);

    private:
        // Constructed in the Reactor constructor (not inside on<Startup>) so that its
        // robot contexts always exist before any reaction can run — on<Startup> handlers
        // across reactors are not guaranteed to be ordered/serialized by NUClear, so
        // on<Trigger<ControllerHandle>> could otherwise race the construction of sim_.
        std::unique_ptr<SimCore> sim_;
        double next_pose_log_ = 0.0;  // sim-time (s) of the next base-pose heartbeat log

        // Repaints the jerseys of the robots whose colour, number or team changed
        void paint_jerseys(const message::Jerseys& jerseys);
        std::unique_ptr<jersey::Painter> painter_;    // null: the model has no paintable jersey
        std::map<std::string, std::string> painted_;  // robot body -> what its jersey shows
        std::atomic<std::uint64_t> livery_generation_{0};
    };

}  // namespace k1sim::module

#endif  // K1SIM_MODULE_SIMULATION_HPP
