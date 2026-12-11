#include "nest/io.h"

#include <cstring>
#include <stdexcept>

namespace nest {

static void putLE(std::ostream& f, const void* p, size_t n) { f.write(static_cast<const char*>(p), static_cast<std::streamsize>(n)); }
static void getLE(std::istream& f, void* p, size_t n) { f.read(static_cast<char*>(p), static_cast<std::streamsize>(n)); }

BinWriter::BinWriter(const std::string& path) : f_(path, std::ios::binary | std::ios::trunc) {}

void BinWriter::u8(uint8_t v) { putLE(f_, &v, 1); }
void BinWriter::u32(uint32_t v) { putLE(f_, &v, 4); }
void BinWriter::u64(uint64_t v) { putLE(f_, &v, 8); }
void BinWriter::i32(int32_t v) { putLE(f_, &v, 4); }
void BinWriter::f64(double v) { putLE(f_, &v, 8); }
void BinWriter::bytes(const void* p, size_t n) { putLE(f_, p, n); }

void BinWriter::fixedString(const std::string& s, size_t width) {
    std::vector<char> buf(width, 0);
    size_t n = std::min(s.size(), width - 1);
    std::memcpy(buf.data(), s.data(), n);
    putLE(f_, buf.data(), width);
}

void BinWriter::magic(const char* m, size_t n) { bytes(m, n); }

BinReader::BinReader(const std::string& path) : f_(path, std::ios::binary) {}
bool BinReader::eof() const { return f_.eof(); }

uint8_t BinReader::u8() { uint8_t v = 0; getLE(f_, &v, 1); return v; }
uint32_t BinReader::u32() { uint32_t v = 0; getLE(f_, &v, 4); return v; }
uint64_t BinReader::u64() { uint64_t v = 0; getLE(f_, &v, 8); return v; }
int32_t BinReader::i32() { int32_t v = 0; getLE(f_, &v, 4); return v; }
double BinReader::f64() { double v = 0.0; getLE(f_, &v, 8); return v; }
void BinReader::bytes(void* p, size_t n) { getLE(f_, p, n); }

std::string BinReader::fixedString(size_t width) {
    std::vector<char> buf(width, 0);
    getLE(f_, buf.data(), width);
    size_t n = 0;
    while (n < width && buf[n] != '\0') ++n;
    return std::string(buf.data(), n);
}

bool BinReader::checkMagic(const char* m, size_t n) {
    char buf[8] = {0};
    getLE(f_, buf, n);
    return std::memcmp(buf, m, n) == 0;
}

std::string dataPath(const std::string& dir, const std::string& name) {
    if (dir.empty()) return name;
    if (dir.back() == '/') return dir + name;
    return dir + "/" + name;
}

void writeRingFile(const std::string& path, const std::vector<Pattern>& patterns) {
    BinWriter w(path);
    w.magic(RING_MAGIC);
    w.u32(FORMAT_VERSION);
    w.u32(static_cast<uint32_t>(patterns.size()));
    for (const Pattern& p : patterns) {
        w.fixedString(p.id, 24);
        w.fixedString(p.name, 48);
        w.u32(p.archetype);
        w.f64(p.minx); w.f64(p.miny); w.f64(p.maxx); w.f64(p.maxy);
        w.u32(static_cast<uint32_t>(p.contours.size()));
        for (const Contour& c : p.contours) {
            w.u32(c.role);
            w.fixedString(c.label, 24);
            w.u32(static_cast<uint32_t>(c.q.size() / 2));
            w.bytes(c.q.data(), c.q.size() * sizeof(int32_t));
        }
        w.u32(static_cast<uint32_t>(p.features.size()));
        for (const Feature& f : p.features) {
            w.u32(f.kind);
            w.u32(f.contourHint);
            w.f64(f.x); w.f64(f.y); w.f64(f.width);
            w.fixedString(f.desc, 64);
        }
    }
}

std::vector<Pattern> readRingFile(const std::string& path) {
    BinReader r(path);
    if (!r.ok() || !r.checkMagic(RING_MAGIC)) throw std::runtime_error("bad ring file: " + path);
    uint32_t ver = r.u32();
    if (ver != FORMAT_VERSION) throw std::runtime_error("unsupported ring version");
    uint32_t np = r.u32();
    std::vector<Pattern> patterns(np);
    for (uint32_t i = 0; i < np; ++i) {
        Pattern& p = patterns[i];
        p.index = i;
        p.id = r.fixedString(24);
        p.name = r.fixedString(48);
        p.archetype = r.u32();
        p.minx = r.f64(); p.miny = r.f64(); p.maxx = r.f64(); p.maxy = r.f64();
        uint32_t nc = r.u32();
        p.contours.resize(nc);
        for (uint32_t c = 0; c < nc; ++c) {
            Contour& co = p.contours[c];
            co.role = r.u32();
            co.label = r.fixedString(24);
            uint32_t npts = r.u32();
            co.q.resize(static_cast<size_t>(npts) * 2);
            if (npts) r.bytes(co.q.data(), co.q.size() * sizeof(int32_t));
        }
        uint32_t nf = r.u32();
        p.features.resize(nf);
        for (uint32_t f = 0; f < nf; ++f) {
            Feature& fe = p.features[f];
            fe.kind = r.u32();
            fe.contourHint = r.u32();
            fe.x = r.f64(); fe.y = r.f64(); fe.width = r.f64();
            fe.desc = r.fixedString(64);
        }
    }
    return patterns;
}

void writePieceFile(const std::string& path, const std::vector<Piece>& pieces) {
    BinWriter w(path);
    w.magic(PIECE_MAGIC);
    w.u32(FORMAT_VERSION);
    w.u32(static_cast<uint32_t>(pieces.size()));
    for (const Piece& p : pieces) {
        w.fixedString(p.id, 16);
        w.fixedString(p.name, 48);
        w.u32(p.shape);
        w.f64(p.area);
        w.f64(p.xmin); w.f64(p.ymin); w.f64(p.xmax); w.f64(p.ymax);
        w.u32(static_cast<uint32_t>(p.pts.size()));
        for (const Vec2& v : p.pts) { w.f64(v.x); w.f64(v.y); }
    }
}

std::vector<Piece> readPieceFile(const std::string& path) {
    BinReader r(path);
    if (!r.ok() || !r.checkMagic(PIECE_MAGIC)) throw std::runtime_error("bad piece file: " + path);
    r.u32();
    uint32_t n = r.u32();
    std::vector<Piece> pieces(n);
    for (uint32_t i = 0; i < n; ++i) {
        Piece& p = pieces[i];
        p.index = i;
        p.id = r.fixedString(16);
        p.name = r.fixedString(48);
        p.shape = r.u32();
        p.area = r.f64();
        p.xmin = r.f64(); p.ymin = r.f64(); p.xmax = r.f64(); p.ymax = r.f64();
        uint32_t np = r.u32();
        p.pts.resize(np);
        for (Vec2& v : p.pts) { v.x = r.f64(); v.y = r.f64(); }
    }
    return pieces;
}

void writeTrialFile(const std::string& path,
                    const std::vector<Slot>& slots,
                    const std::vector<Trial>& trials) {
    BinWriter w(path);
    w.magic(TRIAL_MAGIC);
    w.u32(FORMAT_VERSION);
    w.u32(static_cast<uint32_t>(slots.size()));
    for (const Slot& s : slots) {
        w.u32(s.id); w.u32(s.pattern); w.u32(s.contour);
        w.f64(s.anchor.x); w.f64(s.anchor.y);
        w.f64(s.tangent.x); w.f64(s.tangent.y);
        w.f64(s.normal.x); w.f64(s.normal.y);
        w.f64(s.required); w.f64(s.seatGap);
        w.fixedString(s.tag, 32);
    }
    w.u32(static_cast<uint32_t>(trials.size()));
    for (const Trial& t : trials) {
        w.u32(t.id); w.u32(t.slot); w.u32(t.pattern); w.u32(t.piece); w.u32(t.holeContour);
        w.f64(t.pose.x); w.f64(t.pose.y); w.f64(t.pose.angle);
        w.f64(t.required); w.f64(t.seatGap);
    }
}

void readTrialFile(const std::string& path,
                   std::vector<Slot>& slots,
                   std::vector<Trial>& trials) {
    BinReader r(path);
    if (!r.ok() || !r.checkMagic(TRIAL_MAGIC)) throw std::runtime_error("bad trial file: " + path);
    r.u32();
    uint32_t ns = r.u32();
    slots.resize(ns);
    for (Slot& s : slots) {
        s.id = r.u32(); s.pattern = r.u32(); s.contour = r.u32();
        s.anchor.x = r.f64(); s.anchor.y = r.f64();
        s.tangent.x = r.f64(); s.tangent.y = r.f64();
        s.normal.x = r.f64(); s.normal.y = r.f64();
        s.required = r.f64(); s.seatGap = r.f64();
        s.tag = r.fixedString(32);
    }
    uint32_t nt = r.u32();
    trials.resize(nt);
    for (Trial& t : trials) {
        t.id = r.u32(); t.slot = r.u32(); t.pattern = r.u32();
        t.piece = r.u32(); t.holeContour = r.u32();
        t.pose.x = r.f64(); t.pose.y = r.f64(); t.pose.angle = r.f64();
        t.required = r.f64(); t.seatGap = r.f64();
    }
}

Dataset loadDataset(const std::string& dir) {
    Dataset ds;
    ds.patterns = readRingFile(dataPath(dir, "ring30.rng"));
    ds.pieces = readPieceFile(dataPath(dir, "catalog.pie"));
    readTrialFile(dataPath(dir, "trials.trl"), ds.slots, ds.trials);
    return ds;
}

void saveDataset(const std::string& dir, const Dataset& ds) {
    writeRingFile(dataPath(dir, "ring30.rng"), ds.patterns);
    writePieceFile(dataPath(dir, "catalog.pie"), ds.pieces);
    writeTrialFile(dataPath(dir, "trials.trl"), ds.slots, ds.trials);
}

void writeLinerFile(const std::string& path, const std::vector<Liner>& liners) {
    BinWriter w(path);
    w.magic(LINER_MAGIC);
    w.u32(FORMAT_VERSION);
    w.u32(static_cast<uint32_t>(liners.size()));
    for (const Liner& ln : liners) {
        w.fixedString(ln.id, 16);
        w.u32(ln.grade);
        w.u32(ln.side);
        w.u32(static_cast<uint32_t>(ln.outline.q.size() / 2));
        w.bytes(ln.outline.q.data(), ln.outline.q.size() * sizeof(int32_t));
    }
}

std::vector<Liner> readLinerFile(const std::string& path) {
    BinReader r(path);
    if (!r.ok() || !r.checkMagic(LINER_MAGIC)) throw std::runtime_error("bad liner file: " + path);
    uint32_t ver = r.u32();
    if (ver != FORMAT_VERSION) throw std::runtime_error("unsupported liner version");
    uint32_t n = r.u32();
    std::vector<Liner> liners(n);
    for (uint32_t i = 0; i < n; ++i) {
        Liner& ln = liners[i];
        ln.index = i;
        ln.id = r.fixedString(16);
        ln.grade = r.u32();
        ln.side = r.u32();
        uint32_t npts = r.u32();
        ln.outline.role = ROLE_HOLE;
        ln.outline.label = "liner";
        ln.outline.q.resize(static_cast<size_t>(npts) * 2);
        if (npts) r.bytes(ln.outline.q.data(), ln.outline.q.size() * sizeof(int32_t));
    }
    return liners;
}

void writeLinerJobsFile(const std::string& path, const std::vector<LinerHole>& holes) {
    BinWriter w(path);
    w.magic(LINER_JOB_MAGIC);
    w.u32(FORMAT_VERSION);
    w.u32(static_cast<uint32_t>(holes.size()));
    for (const LinerHole& h : holes) {
        w.fixedString(h.id, 16);
        w.u32(h.grade);
        w.u32(h.family);
        w.u32(h.plannedSide);
        w.f64(h.required);
        w.f64(h.jitter.x);
        w.f64(h.jitter.y);
        w.f64(h.jitter.angle);
        w.u32(static_cast<uint32_t>(h.outline.q.size() / 2));
        w.bytes(h.outline.q.data(), h.outline.q.size() * sizeof(int32_t));
    }
}

std::vector<LinerHole> readLinerJobsFile(const std::string& path) {
    BinReader r(path);
    if (!r.ok() || !r.checkMagic(LINER_JOB_MAGIC))
        throw std::runtime_error("bad liner jobs file: " + path);
    uint32_t ver = r.u32();
    if (ver != FORMAT_VERSION) throw std::runtime_error("unsupported liner jobs version");
    uint32_t n = r.u32();
    std::vector<LinerHole> holes(n);
    for (uint32_t i = 0; i < n; ++i) {
        LinerHole& h = holes[i];
        h.index = i;
        h.id = r.fixedString(16);
        h.grade = r.u32();
        h.family = r.u32();
        h.plannedSide = r.u32();
        h.required = r.f64();
        h.jitter.x = r.f64();
        h.jitter.y = r.f64();
        h.jitter.angle = r.f64();
        uint32_t npts = r.u32();
        h.outline.role = ROLE_HOLE;
        h.outline.label = "hole";
        h.outline.q.resize(static_cast<size_t>(npts) * 2);
        if (npts) r.bytes(h.outline.q.data(), h.outline.q.size() * sizeof(int32_t));
    }
    return holes;
}

LinerCorpus loadLinerCorpus(const std::string& dir) {
    LinerCorpus corpus;
    corpus.liners = readLinerFile(dataPath(dir, "liners.lnr"));
    corpus.holes = readLinerJobsFile(dataPath(dir, "liner_jobs.ljb"));
    return corpus;
}

void saveLinerCorpus(const std::string& dir, const LinerCorpus& corpus) {
    writeLinerFile(dataPath(dir, "liners.lnr"), corpus.liners);
    writeLinerJobsFile(dataPath(dir, "liner_jobs.ljb"), corpus.holes);
}

}  // namespace nest
