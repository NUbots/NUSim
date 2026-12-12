#ifndef K1SIM_SHARED_SIM_PERCEPTION_HPP
#define K1SIM_SHARED_SIM_PERCEPTION_HPP

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

// Which parts of NUbots' perception come from the sim's ground truth instead of vision + localisation.
// tools/match.py keeps the current channels in the session's session.json ("perception"), and applies a change
// a window leaves in perception.json to every NUbots robot during the game.

namespace k1sim::perception {

    struct Channels {
        bool field  = false;  // the robot's own pose on the field
        bool ball   = false;
        bool robots = false;  // the other robots

        bool operator==(const Channels&) const = default;
    };

    inline Channels from_json(const nlohmann::json& json, const Channels& fallback = {}) {
        if (!json.is_object()) {
            return fallback;
        }
        return {json.value("field", fallback.field),
                json.value("ball", fallback.ball),
                json.value("robots", fallback.robots)};
    }

    inline nlohmann::json to_json(const Channels& channels) {
        return {{"field", channels.field}, {"ball", channels.ball}, {"robots", channels.robots}};
    }

    // The channels in force, or about to be: a change still waiting for tools/match.py, else session.json's.
    inline Channels read(const std::filesystem::path& session) {
        const auto parse = [](const std::filesystem::path& path) {
            std::ifstream file(path);
            return nlohmann::json::parse(file, nullptr, false);
        };
        const nlohmann::json json = parse(session / "session.json");
        const Channels running =
            from_json(json.is_object() ? json.value("perception", nlohmann::json()) : nlohmann::json());
        if (std::filesystem::exists(session / "perception.json")) {
            return from_json(parse(session / "perception.json"), running);
        }
        return running;
    }

    // Asks tools/match.py to change the channels. Written whole and renamed into place, so it is never read half done.
    inline void request(const std::filesystem::path& session, const Channels& channels) {
        const auto partial = session / "perception.json.tmp";
        std::ofstream(partial) << to_json(channels).dump();
        std::filesystem::rename(partial, session / "perception.json");
    }

    // One word for the summary line.
    inline std::string describe(const Channels& channels) {
        if (channels.field && channels.ball && channels.robots) {
            return "ground truth";
        }
        if (!channels.field && !channels.ball && !channels.robots) {
            return "vision";
        }
        return "part ground truth";
    }

}  // namespace k1sim::perception

#endif  // K1SIM_SHARED_SIM_PERCEPTION_HPP
