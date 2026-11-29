#ifndef K1SIM_MODULE_SIMULATION_JERSEY_HPP
#define K1SIM_MODULE_SIMULATION_JERSEY_HPP

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace k1sim::jersey {

    using Rgb = std::array<unsigned char, 3>;

    // The GameController's jersey colours, in its numbering: blue, red, yellow, black, white, green, orange, purple,
    // brown, gray. The same shades as the browser viewer's GC_COLOURS (module/WebViewer/web/viewer.js).
    inline constexpr std::array<Rgb, 10> GC_COLOURS{{{0x25, 0x63, 0xeb},
                                                     {0xdc, 0x26, 0x26},
                                                     {0xfa, 0xcc, 0x15},
                                                     {0x1f, 0x29, 0x37},
                                                     {0xf8, 0xfa, 0xfc},
                                                     {0x16, 0xa3, 0x4a},
                                                     {0xf9, 0x73, 0x16},
                                                     {0x93, 0x33, 0xea},
                                                     {0x92, 0x40, 0x0e},
                                                     {0x9c, 0xa3, 0xaf}}};

    // A rectangle in texture pixels, row 0 at the top
    struct Rect {
        double x = 0, y = 0, w = 0, h = 0;
    };

    // Where the chest's sides lie in the jersey texture: models/k1/meshes/livery/Trunk_jersey.json, written by
    // models/k1/generate_livery.py. In each side's rectangle, up is up and right is right as seen facing that side.
    struct Layout {
        int width               = 0;
        int height              = 0;
        double pixels_per_metre = 0;
        Rect front, back, left, right;
        double front_free_from = 0;  // the row below the Booster logo on the front
    };
    Layout load_layout(const std::filesystem::path& path);

    // An image to paint, row 0 at the top (as MuJoCo keeps a texture loaded from a PNG)
    struct Image {
        int width                   = 0;
        int height                  = 0;
        int channels                = 3;  // 3 = RGB, 4 = RGBA
        const unsigned char* pixels = nullptr;
    };

    struct Design {
        Rgb colour{};
        int number = 0;    // player number, 0 = none
        Image logo;        // the team's logo; pixels == nullptr: none
        std::string name;  // the team's name, written on the front when there is no logo
    };

    // The numbers' font: Roboto, from the Dear ImGui sources the build fetches
    std::filesystem::path default_font();

    // The colour that reads on top of a jersey colour: white on dark colours, near black on light ones
    Rgb ink(const Rgb& colour);

    class Painter {
    public:
        // Without the font (an empty or unreadable path) jerseys get their colour and logo but no numbers or names
        Painter(Layout layout, const std::filesystem::path& font);
        ~Painter();

        const Layout& layout() const {
            return layout_;
        }
        bool has_font() const {
            return font_ != nullptr;
        }

        // Paints the jersey: team colour all over, the number on the back, both sides and the front, and the logo
        // (or name) on the front. rgb is layout().width x layout().height x 3, row 0 at the top.
        void paint(const Design& design, std::vector<unsigned char>& rgb) const;

    private:
        struct Font;

        // Text centred in the box, as large as fits
        void text(std::vector<unsigned char>& rgb, const std::string& s, const Rect& box, const Rgb& colour) const;

        Layout layout_;
        std::unique_ptr<Font> font_;
    };

}  // namespace k1sim::jersey

#endif  // K1SIM_MODULE_SIMULATION_JERSEY_HPP
