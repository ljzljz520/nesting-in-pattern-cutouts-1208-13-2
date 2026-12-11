#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nest {

// Tightly packed RGB image (3 bytes per pixel, row-major, top row first).
struct Image {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;

    Image() = default;
    Image(int w, int h, uint8_t r = 255, uint8_t g = 255, uint8_t b = 255);

    void resize(int w, int h, uint8_t r = 255, uint8_t g = 255, uint8_t b = 255);
    void fill(uint8_t r, uint8_t g, uint8_t b);
    void setPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b);
    void getPixel(int x, int y, uint8_t& r, uint8_t& g, uint8_t& b) const;
    // Blend a color over the pixel with alpha in [0,1].
    void blendPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b, double alpha);
};

// Encode an RGB image as 8-bit true-color PNG using zlib. Returns false on I/O
// or compression failure.
bool writePng(const std::string& path, const Image& img);

// Encode to an in-memory PNG byte buffer (used for SVG data-URI embedding).
std::vector<uint8_t> encodePng(const Image& img);

}  // namespace nest
