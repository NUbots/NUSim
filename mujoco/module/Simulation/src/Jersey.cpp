#include "module/Simulation/src/Jersey.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <stdexcept>

// stb_truetype, as shipped with Dear ImGui (already fetched for the viewer); private to this file
#define STB_TRUETYPE_IMPLEMENTATION
#define STBTT_STATIC
#include "imstb_truetype.h"

namespace k1sim::jersey {

    struct Painter::Font {
        std::vector<unsigned char> data;
        stbtt_fontinfo info{};
    };

    namespace {

        Rect rect(const nlohmann::json& j) {
            return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>(), j.at(3).get<double>()};
        }

        // Shrinks a rectangle about its centre
        Rect inset(const Rect& r, double fx, double fy) {
            return {r.x + r.w * (1 - fx) / 2, r.y + r.h * (1 - fy) / 2, r.w * fx, r.h * fy};
        }

        void blend(std::vector<unsigned char>& rgb, int width, int height, int x, int y, const Rgb& c, double alpha) {
            if (x < 0 || y < 0 || x >= width || y >= height || alpha <= 0) {
                return;
            }
            unsigned char* p = &rgb[(static_cast<std::size_t>(y) * width + x) * 3];
            for (int k = 0; k < 3; ++k) {
                p[k] = static_cast<unsigned char>(std::lround(p[k] + (c[k] - p[k]) * std::min(alpha, 1.0)));
            }
        }

        // The image, as large as fits in the box and centred in it, averaging the source pixels under each target
        void draw_image(std::vector<unsigned char>& rgb, int width, int height, const Image& image, const Rect& box) {
            const double scale = std::min(box.w / image.width, box.h / image.height);
            const int w        = std::max(1, static_cast<int>(image.width * scale));
            const int h        = std::max(1, static_cast<int>(image.height * scale));
            const int x0       = static_cast<int>(box.x + (box.w - w) / 2);
            const int y0       = static_cast<int>(box.y + (box.h - h) / 2);
            for (int y = 0; y < h; ++y) {
                const int sy0 = y * image.height / h, sy1 = std::max(sy0 + 1, (y + 1) * image.height / h);
                for (int x = 0; x < w; ++x) {
                    const int sx0 = x * image.width / w, sx1 = std::max(sx0 + 1, (x + 1) * image.width / w);
                    double sum[4]{};
                    for (int sy = sy0; sy < sy1; ++sy) {
                        for (int sx = sx0; sx < sx1; ++sx) {
                            const unsigned char* s =
                                image.pixels + (static_cast<std::size_t>(sy) * image.width + sx) * image.channels;
                            const double a = image.channels == 4 ? s[3] / 255.0 : 1.0;
                            for (int k = 0; k < 3; ++k) {
                                sum[k] += s[k] * a;  // premultiplied, so transparent pixels add no colour
                            }
                            sum[3] += a;
                        }
                    }
                    const double n = static_cast<double>(sy1 - sy0) * (sx1 - sx0);
                    if (sum[3] <= 0) {
                        continue;
                    }
                    const Rgb c{static_cast<unsigned char>(std::lround(sum[0] / sum[3])),
                                static_cast<unsigned char>(std::lround(sum[1] / sum[3])),
                                static_cast<unsigned char>(std::lround(sum[2] / sum[3]))};
                    blend(rgb, width, height, x0 + x, y0 + y, c, sum[3] / n);
                }
            }
        }

    }  // namespace

    Layout load_layout(const std::filesystem::path& path) {
        std::ifstream in(path);
        if (!in) {
            throw std::runtime_error("cannot read jersey layout " + path.string());
        }
        const auto j = nlohmann::json::parse(in);
        Layout layout;
        layout.width            = j.at("texture").at(0).get<int>();
        layout.height           = j.at("texture").at(1).get<int>();
        layout.pixels_per_metre = j.at("pixels_per_metre").get<double>();
        layout.front            = rect(j.at("front"));
        layout.back             = rect(j.at("back"));
        layout.left             = rect(j.at("left"));
        layout.right            = rect(j.at("right"));
        layout.front_free_from  = j.at("front_free_from").get<double>();
        return layout;
    }

    std::filesystem::path default_font() {
        return K1SIM_JERSEY_FONT;
    }

    Rgb ink(const Rgb& colour) {
        const double luminance = (0.2126 * colour[0] + 0.7152 * colour[1] + 0.0722 * colour[2]) / 255.0;
        return luminance > 0.55 ? Rgb{0x1a, 0x1e, 0x2b} : Rgb{0xf5, 0xf5, 0xf5};
    }

    Painter::Painter(Layout layout, const std::filesystem::path& font) : layout_(layout) {
        std::ifstream in(font, std::ios::binary);
        if (font.empty() || !in) {
            return;
        }
        auto f  = std::make_unique<Font>();
        f->data = std::vector<unsigned char>(std::istreambuf_iterator<char>(in), {});
        if (stbtt_InitFont(&f->info, f->data.data(), stbtt_GetFontOffsetForIndex(f->data.data(), 0)) != 0) {
            font_ = std::move(f);
        }
    }

    Painter::~Painter() = default;

    void Painter::text(std::vector<unsigned char>& rgb,
                       const std::string& s,
                       const Rect& box,
                       const Rgb& colour) const {
        if (font_ == nullptr || s.empty()) {
            return;
        }
        const stbtt_fontinfo* info = &font_->info;

        // Lay the glyphs out at the box's height, then shrink to fit its width and centre the ink
        auto measure = [&](float scale, int& ink_x0, int& ink_y0, int& ink_x1, int& ink_y1) {
            float pen = 0;
            ink_x0 = ink_y0 = 1 << 20;
            ink_x1 = ink_y1 = -(1 << 20);
            for (std::size_t i = 0; i < s.size(); ++i) {
                int x0, y0, x1, y1, advance, bearing;
                stbtt_GetCodepointBitmapBox(info, s[i], scale, scale, &x0, &y0, &x1, &y1);
                stbtt_GetCodepointHMetrics(info, s[i], &advance, &bearing);
                if (x1 > x0) {
                    ink_x0 = std::min(ink_x0, static_cast<int>(pen) + x0);
                    ink_x1 = std::max(ink_x1, static_cast<int>(pen) + x1);
                    ink_y0 = std::min(ink_y0, y0);
                    ink_y1 = std::max(ink_y1, y1);
                }
                pen += advance * scale;
                if (i + 1 < s.size()) {
                    pen += stbtt_GetCodepointKernAdvance(info, s[i], s[i + 1]) * scale;
                }
            }
        };
        float scale = stbtt_ScaleForPixelHeight(info, static_cast<float>(box.h));
        int ix0, iy0, ix1, iy1;
        measure(scale, ix0, iy0, ix1, iy1);
        if (ix1 <= ix0) {
            return;
        }
        scale *= static_cast<float>(std::min(box.w / (ix1 - ix0), box.h / (iy1 - iy0)));
        measure(scale, ix0, iy0, ix1, iy1);
        const double origin_x = box.x + (box.w - (ix1 - ix0)) / 2 - ix0;
        const double origin_y = box.y + (box.h - (iy1 - iy0)) / 2 - iy0;  // the baseline

        float pen = 0;
        for (std::size_t i = 0; i < s.size(); ++i) {
            int w, h, xoff, yoff, advance, bearing;
            unsigned char* glyph = stbtt_GetCodepointBitmap(info, scale, scale, s[i], &w, &h, &xoff, &yoff);
            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x) {
                    blend(rgb,
                          layout_.width,
                          layout_.height,
                          static_cast<int>(origin_x + pen) + xoff + x,
                          static_cast<int>(origin_y) + yoff + y,
                          colour,
                          glyph[y * w + x] / 255.0);
                }
            }
            stbtt_FreeBitmap(glyph, nullptr);
            stbtt_GetCodepointHMetrics(info, s[i], &advance, &bearing);
            pen += advance * scale;
            if (i + 1 < s.size()) {
                pen += stbtt_GetCodepointKernAdvance(info, s[i], s[i + 1]) * scale;
            }
        }
    }

    void Painter::paint(const Design& design, std::vector<unsigned char>& rgb) const {
        rgb.resize(static_cast<std::size_t>(layout_.width) * layout_.height * 3);
        for (std::size_t i = 0; i < rgb.size(); i += 3) {
            std::copy(design.colour.begin(), design.colour.end(), rgb.begin() + static_cast<std::ptrdiff_t>(i));
        }
        const Rgb on_top     = ink(design.colour);
        const std::string no = design.number > 0 ? std::to_string(design.number) : "";

        // Back: the big number. Sides: a smaller one.
        text(rgb, no, inset(layout_.back, 0.8, 0.6), on_top);
        text(rgb, no, inset(layout_.left, 0.75, 0.38), on_top);
        text(rgb, no, inset(layout_.right, 0.75, 0.38), on_top);

        // Front, below the Booster logo: the team's logo (or name) over the number
        const Rect& f = layout_.front;
        const Rect free{f.x, layout_.front_free_from, f.w, f.y + f.h - layout_.front_free_from};
        const Rect upper{free.x, free.y, free.w, free.h * 0.52};
        const Rect lower{free.x, free.y + free.h * 0.52, free.w, free.h * 0.48};
        if (design.logo.pixels != nullptr && design.logo.width > 0 && design.logo.height > 0) {
            draw_image(rgb, layout_.width, layout_.height, design.logo, inset(upper, 0.62, 0.86));
        }
        else {
            text(rgb, design.name, inset(upper, 0.82, 0.3), on_top);
        }
        text(rgb, no, inset(lower, 0.6, 0.7), on_top);
    }

}  // namespace k1sim::jersey
