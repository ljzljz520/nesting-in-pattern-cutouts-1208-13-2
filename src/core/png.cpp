#include "nest/png.h"

#include <zlib.h>

#include <array>
#include <cstring>
#include <fstream>

namespace nest {

Image::Image(int w, int h, uint8_t r, uint8_t g, uint8_t b) {
    resize(w, h, r, g, b);
}

void Image::resize(int w, int h, uint8_t r, uint8_t g, uint8_t b) {
    width = w > 0 ? w : 0;
    height = h > 0 ? h : 0;
    rgb.assign(static_cast<size_t>(width) * height * 3, 0);
    fill(r, g, b);
}

void Image::fill(uint8_t r, uint8_t g, uint8_t b) {
    for (size_t i = 0; i + 2 < rgb.size(); i += 3) {
        rgb[i] = r;
        rgb[i + 1] = g;
        rgb[i + 2] = b;
    }
}

void Image::setPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
    if (x < 0 || y < 0 || x >= width || y >= height) return;
    size_t i = (static_cast<size_t>(y) * width + x) * 3;
    rgb[i] = r;
    rgb[i + 1] = g;
    rgb[i + 2] = b;
}

void Image::getPixel(int x, int y, uint8_t& r, uint8_t& g, uint8_t& b) const {
    if (x < 0 || y < 0 || x >= width || y >= height) {
        r = g = b = 0;
        return;
    }
    size_t i = (static_cast<size_t>(y) * width + x) * 3;
    r = rgb[i];
    g = rgb[i + 1];
    b = rgb[i + 2];
}

void Image::blendPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b, double alpha) {
    if (x < 0 || y < 0 || x >= width || y >= height || alpha <= 0.0) return;
    if (alpha >= 1.0) {
        setPixel(x, y, r, g, b);
        return;
    }
    size_t i = (static_cast<size_t>(y) * width + x) * 3;
    for (int c = 0; c < 3; ++c) {
        double cur = rgb[i + c];
        double add = c == 0 ? r : c == 1 ? g : b;
        rgb[i + c] = static_cast<uint8_t>(cur * (1.0 - alpha) + add * alpha + 0.5);
    }
}

namespace {

uint32_t crc32Table[256];
bool crcReady = false;

void initCrc() {
    for (uint32_t n = 0; n < 256; ++n) {
        uint32_t c = n;
        for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        crc32Table[n] = c;
    }
    crcReady = true;
}

uint32_t crc32Bytes(const uint8_t* data, size_t n) {
    if (!crcReady) initCrc();
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) c = crc32Table[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

void appendU32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(v & 0xFF));
}

void appendChunk(std::vector<uint8_t>& out, const char type[4],
                 const std::vector<uint8_t>& data) {
    appendU32(out, static_cast<uint32_t>(data.size()));
    size_t typePos = out.size();
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(type[i]));
    size_t crcStart = typePos;
    out.insert(out.end(), data.begin(), data.end());
    uint32_t crc = crc32Bytes(out.data() + crcStart, 4 + data.size());
    appendU32(out, crc);
}

}  // namespace

std::vector<uint8_t> encodePng(const Image& img) {
    std::vector<uint8_t> png;
    static const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    png.insert(png.end(), sig, sig + 8);

    std::vector<uint8_t> ihdr(13, 0);
    auto putBe = [&](size_t off, uint32_t v) {
        ihdr[off] = static_cast<uint8_t>((v >> 24) & 0xFF);
        ihdr[off + 1] = static_cast<uint8_t>((v >> 16) & 0xFF);
        ihdr[off + 2] = static_cast<uint8_t>((v >> 8) & 0xFF);
        ihdr[off + 3] = static_cast<uint8_t>(v & 0xFF);
    };
    putBe(0, static_cast<uint32_t>(img.width));
    putBe(4, static_cast<uint32_t>(img.height));
    ihdr[8] = 8;   // bit depth
    ihdr[9] = 2;   // color type: truecolor RGB
    ihdr[10] = 0;  // compression
    ihdr[11] = 0;  // filter
    ihdr[12] = 0;  // interlace
    appendChunk(png, "IHDR", ihdr);

    const size_t rowBytes = static_cast<size_t>(img.width) * 3;
    std::vector<uint8_t> raw(static_cast<size_t>(img.height) * (rowBytes + 1));
    for (int y = 0; y < img.height; ++y) {
        size_t rowStart = static_cast<size_t>(y) * (rowBytes + 1);
        raw[rowStart] = 0;  // filter: none
        std::memcpy(raw.data() + rowStart + 1,
                    img.rgb.data() + static_cast<size_t>(y) * rowBytes, rowBytes);
    }

    uLongf bound = compressBound(static_cast<uLong>(raw.size()));
    std::vector<uint8_t> idat(bound);
    uLongf compLen = bound;
    int zr = compress2(idat.data(), &compLen, raw.data(),
                       static_cast<uLong>(raw.size()), Z_DEFAULT_COMPRESSION);
    if (zr != Z_OK) return {};
    idat.resize(compLen);
    appendChunk(png, "IDAT", idat);

    std::vector<uint8_t> iend;
    appendChunk(png, "IEND", iend);
    return png;
}

bool writePng(const std::string& path, const Image& img) {
    std::vector<uint8_t> png = encodePng(img);
    if (png.empty()) return false;
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(png.data()),
            static_cast<std::streamsize>(png.size()));
    return static_cast<bool>(f);
}

}  // namespace nest
