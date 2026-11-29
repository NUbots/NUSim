#ifndef K1SIM_SHARED_SIM_LIVERY_HPP
#define K1SIM_SHARED_SIM_LIVERY_HPP

#include <atomic>
#include <cstdint>
#include <mujoco/mujoco.h>
#include <string_view>
#include <vector>

namespace k1sim::livery {

    // Each robot's jersey texture is "<prefix>k1_jersey" (models/k1/K1_22dof.xml); module::Simulation repaints them
    // in the team's colours, with the player number and team logo, from the GameController's packets.
    inline constexpr std::string_view JERSEY = "k1_jersey";

    inline bool is_jersey(const char* name) {
        const std::string_view n = name != nullptr ? name : "";
        return n.size() >= JERSEY.size() && n.substr(n.size() - JERSEY.size()) == JERSEY;
    }

    // Keeps a render context's copy of the jerseys current: mjr_makeContext uploads every texture once, so a repaint
    // reaches the GPU only through mjr_uploadTexture.
    class JerseyUploader {
    public:
        explicit JerseyUploader(const mjModel* m) {
            for (int t = 0; t < m->ntex; ++t) {
                if (is_jersey(mj_id2name(m, mjOBJ_TEXTURE, t))) {
                    textures_.push_back(t);
                }
            }
        }

        // Uploads the jerseys if they were repainted since the last call. The caller holds the sim mutex (the
        // painter writes tex_data under it) and has the context's GL context current.
        void refresh(const mjModel* m, const mjrContext* con, const std::atomic<std::uint64_t>* generation) {
            if (generation == nullptr) {
                return;
            }
            const std::uint64_t now = generation->load(std::memory_order_acquire);
            if (now == seen_) {
                return;
            }
            for (const int t : textures_) {
                mjr_uploadTexture(m, con, t);
            }
            seen_ = now;
        }

    private:
        std::vector<int> textures_;
        std::uint64_t seen_ = 0;
    };

}  // namespace k1sim::livery

#endif  // K1SIM_SHARED_SIM_LIVERY_HPP
