// Jerseys: the painter puts the team colour, number and name or logo where the chest's texture layout says, and
// every robot gets its own jersey texture that SimCore can repaint without touching the others.
//
// With $K1SIM_JERSEY_DUMP set to a directory, the painted jerseys are written there as PPM images.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "module/Simulation/src/Jersey.hpp"
#include "module/Simulation/src/SimCore.hpp"
#include "shared/sim/RobotIdentity.hpp"
#include "shared/util/Config.hpp"

namespace {

    using namespace k1sim;

    void require(bool condition, const std::string& label) {
        if (!condition) {
            throw std::runtime_error(label);
        }
    }

    // Pixels in the rectangle that are the given colour (within 40 per channel)
    double share(const std::vector<unsigned char>& rgb, int width, const jersey::Rect& r, const jersey::Rgb& c) {
        int hits = 0, total = 0;
        for (int y = static_cast<int>(r.y); y < static_cast<int>(r.y + r.h); ++y) {
            for (int x = static_cast<int>(r.x); x < static_cast<int>(r.x + r.w); ++x) {
                const unsigned char* p = &rgb[(static_cast<std::size_t>(y) * width + x) * 3];
                hits += std::abs(p[0] - c[0]) < 40 && std::abs(p[1] - c[1]) < 40 && std::abs(p[2] - c[2]) < 40;
                ++total;
            }
        }
        return static_cast<double>(hits) / total;
    }

    std::uint32_t crc32(const unsigned char* data, std::size_t n, std::uint32_t crc = 0) {
        crc = ~crc;
        for (std::size_t i = 0; i < n; ++i) {
            crc ^= data[i];
            for (int k = 0; k < 8; ++k) {
                crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
            }
        }
        return ~crc;
    }

    // A small RGBA PNG, uncompressed (zlib "stored" blocks)
    void write_png(const std::filesystem::path& path, int w, int h, const std::vector<unsigned char>& rgba) {
        std::vector<unsigned char> raw;
        for (int y = 0; y < h; ++y) {
            raw.push_back(0);  // no filter
            raw.insert(raw.end(), rgba.begin() + y * w * 4, rgba.begin() + (y + 1) * w * 4);
        }
        std::vector<unsigned char> z{0x78,
                                     0x01,
                                     1,
                                     static_cast<unsigned char>(raw.size()),
                                     static_cast<unsigned char>(raw.size() >> 8),
                                     static_cast<unsigned char>(~raw.size()),
                                     static_cast<unsigned char>(~raw.size() >> 8)};
        z.insert(z.end(), raw.begin(), raw.end());
        std::uint32_t a = 1, b = 0;
        for (unsigned char c : raw) {
            a = (a + c) % 65521;
            b = (b + a) % 65521;
        }
        const std::uint32_t adler = (b << 16) | a;
        for (int s = 24; s >= 0; s -= 8) {
            z.push_back(static_cast<unsigned char>(adler >> s));
        }

        std::ofstream out(path, std::ios::binary);
        auto u32 = [&](std::uint32_t v) {
            for (int s = 24; s >= 0; s -= 8) {
                out.put(static_cast<char>(v >> s));
            }
        };
        auto chunk = [&](const char* type, const std::vector<unsigned char>& data) {
            u32(static_cast<std::uint32_t>(data.size()));
            std::vector<unsigned char> body(type, type + 4);
            body.insert(body.end(), data.begin(), data.end());
            out.write(reinterpret_cast<const char*>(body.data()), static_cast<std::streamsize>(body.size()));
            u32(crc32(body.data(), body.size()));
        };
        out.write("\x89PNG\r\n\x1a\n", 8);
        chunk("IHDR", {0, 0, 0, static_cast<unsigned char>(w), 0, 0, 0, static_cast<unsigned char>(h), 8, 6, 0, 0, 0});
        chunk("IDAT", z);
        chunk("IEND", {});
    }

    void dump(const std::vector<unsigned char>& rgb, int w, int h, const std::string& name) {
        const char* dir = std::getenv("K1SIM_JERSEY_DUMP");
        if (dir == nullptr) {
            return;
        }
        std::ofstream out(std::filesystem::path(dir) / (name + ".ppm"), std::ios::binary);
        out << "P6\n" << w << " " << h << "\n255\n";
        out.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
    }

}  // namespace

int main() {
    try {
        const auto layout = jersey::load_layout(config::resolve_path("models/k1/meshes/livery/Trunk_jersey.json"));
        const jersey::Painter painter(layout, jersey::default_font());
        require(painter.has_font(), "jersey font loads");

        // Red jersey, number 7, no logo: white number on the back and sides, the team's name on the front
        const jersey::Rgb red = jersey::GC_COLOURS[1];
        const jersey::Rgb ink = jersey::ink(red);
        require(ink[0] > 200, "white ink on red");
        jersey::Design design;
        design.colour = red;
        design.number = 7;
        design.name   = "NUbots";
        std::vector<unsigned char> rgb;
        painter.paint(design, rgb);
        dump(rgb, layout.width, layout.height, "red_7");
        require(rgb.size() == static_cast<std::size_t>(layout.width) * layout.height * 3, "full texture");
        require(std::equal(red.begin(), red.end(), rgb.begin()), "team colour everywhere else");
        for (const auto* side : {&layout.back, &layout.left, &layout.right}) {
            const double number = share(rgb, layout.width, *side, ink);
            require(number > 0.03 && number < 0.5, "number painted on the back and sides");
        }
        const jersey::Rect above_logo{layout.front.x,
                                      layout.front.y,
                                      layout.front.w,
                                      layout.front_free_from - layout.front.y};
        require(share(rgb, layout.width, above_logo, ink) == 0, "nothing under the Booster logo");
        const jersey::Rect name{layout.front.x,
                                layout.front_free_from,
                                layout.front.w,
                                (layout.front.y + layout.front.h - layout.front_free_from) * 0.5};
        require(share(rgb, layout.width, name, ink) > 0.01, "team name on the front");

        // A logo: a 4x2 green square in its left half, transparent right half
        const auto logos = std::filesystem::temp_directory_path() / "k1sim_test_jersey_logos";
        std::filesystem::create_directories(logos);
        std::vector<unsigned char> logo(4 * 2 * 4, 0);
        for (int y = 0; y < 2; ++y) {
            for (int x = 0; x < 2; ++x) {
                unsigned char* p = &logo[(y * 4 + x) * 4];
                p[1] = p[3] = 255;
            }
        }
        write_png(logos / "42.png", 4, 2, logo);

        // Two robots: each its own jersey; the logo is loaded as a texture
        const auto gains = config::load("gains.yaml");
        SimCore::Config cfg;
        cfg.model_path = config::field_scene(config::load("simulation.yaml"));
        cfg.robots     = 2;
        cfg.logo_dir   = logos.string();
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            cfg.kp[j] = gains["kp"][j].as<double>();
            cfg.kd[j] = gains["kd"][j].as<double>();
        }
        SimCore sim(cfg);
        sim.load_model();
        const mjModel* m = sim.model();

        const int first  = mj_name2id(m, mjOBJ_TEXTURE, "k1_jersey");
        const int second = mj_name2id(m, mjOBJ_TEXTURE, (robot_prefix(1) + "k1_jersey").c_str());
        require(first >= 0 && second >= 0 && first != second, "one jersey texture per robot");
        for (const int t : {first, second}) {
            require(m->tex_width[t] == layout.width && m->tex_height[t] == layout.height && m->tex_nchannel[t] == 3,
                    "jersey texture matches the layout");
        }
        const int team_logo = mj_name2id(m, mjOBJ_TEXTURE, "team_logo_42");
        require(team_logo >= 0 && m->tex_width[team_logo] == 4 && m->tex_height[team_logo] == 2
                    && m->tex_nchannel[team_logo] == 4,
                "team logo loaded as an RGBA texture");
        const unsigned char* logo_px = m->tex_data + m->tex_adr[team_logo];
        require(logo_px[1] == 255 && logo_px[3] == 255 && logo_px[3 * 4 + 3] == 0, "logo pixels, top row first");

        // Repaint the second robot's jersey blue with the logo; the first keeps its plain white
        design.colour = jersey::GC_COLOURS[0];
        design.logo   = {m->tex_width[team_logo], m->tex_height[team_logo], 4, logo_px};
        painter.paint(design, rgb);
        dump(rgb, layout.width, layout.height, "blue_7_logo");
        const int logo_material = mj_name2id(m, mjOBJ_MATERIAL, (robot_prefix(1) + "k1_logo").c_str());
        const float white[4]{1, 1, 1, 1};
        sim.repaint(second, rgb, logo_material, white);
        require(std::equal(rgb.begin(), rgb.end(), m->tex_data + m->tex_adr[second]), "repainted jersey");
        require(m->tex_data[m->tex_adr[first]] == m->tex_data[m->tex_adr[first] + 3]
                    && m->tex_data[m->tex_adr[first]] > 200,
                "other robot's jersey untouched");
        require(m->mat_rgba[4 * logo_material] == 1.0F, "logo material recoloured");
        const jersey::Rect upper{layout.front.x, layout.front_free_from, layout.front.w, name.h};
        require(share(rgb, layout.width, upper, {0, 255, 0}) > 0.05, "logo on the front");

        std::filesystem::remove_all(logos);
        std::puts("test_jersey: OK");
        return 0;
    }
    catch (const std::exception& e) {
        std::fprintf(stderr, "test_jersey: FAIL: %s\n", e.what());
        return 1;
    }
}
