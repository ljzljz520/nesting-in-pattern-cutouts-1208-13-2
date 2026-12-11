#pragma once

#include "nest/liner.h"
#include "nest/model.h"
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace nest {

// Little-endian binary serialization for the deterministic dataset.
//   <dir>/ring30.rng   30 ring patterns with dense polylines
//   <dir>/catalog.pie  20 small cut pieces with IDs
//   <dir>/trials.trl   250 slots + 5000 local placement trials
//   <dir>/liners.lnr   10 catalog liners (5 aperture grades x left/right)
//   <dir>/liner_jobs.ljb  inspection holes for the liner fitting flow
const char* const RING_MAGIC = "NESTRNG1";
const char* const PIECE_MAGIC = "NESTPIE1";
const char* const TRIAL_MAGIC = "NESTTRL1";
const char* const LINER_MAGIC = "NESTLNR1";
const char* const LINER_JOB_MAGIC = "NESTLJB1";
const uint32_t FORMAT_VERSION = 1;

class BinWriter {
public:
    explicit BinWriter(const std::string& path);
    bool ok() const { return f_.good(); }
    void u8(uint8_t v);
    void u32(uint32_t v);
    void u64(uint64_t v);
    void i32(int32_t v);
    void f64(double v);
    void bytes(const void* p, size_t n);
    void fixedString(const std::string& s, size_t width);
    void magic(const char* m, size_t n = 8);
private:
    std::ofstream f_;
};

class BinReader {
public:
    explicit BinReader(const std::string& path);
    bool ok() const { return f_.good(); }
    bool eof() const;
    uint8_t u8();
    uint32_t u32();
    uint64_t u64();
    int32_t i32();
    double f64();
    void bytes(void* p, size_t n);
    std::string fixedString(size_t width);
    bool checkMagic(const char* m, size_t n = 8);
private:
    std::ifstream f_;
};

void writeRingFile(const std::string& path, const std::vector<Pattern>& patterns);
std::vector<Pattern> readRingFile(const std::string& path);

void writePieceFile(const std::string& path, const std::vector<Piece>& pieces);
std::vector<Piece> readPieceFile(const std::string& path);

void writeTrialFile(const std::string& path,
                   const std::vector<Slot>& slots,
                   const std::vector<Trial>& trials);
void readTrialFile(const std::string& path,
                   std::vector<Slot>& slots,
                   std::vector<Trial>& trials);

// Load all three files from a dataset directory.
Dataset loadDataset(const std::string& dir);
void saveDataset(const std::string& dir, const Dataset& ds);

void writeLinerFile(const std::string& path, const std::vector<Liner>& liners);
std::vector<Liner> readLinerFile(const std::string& path);

void writeLinerJobsFile(const std::string& path, const std::vector<LinerHole>& holes);
std::vector<LinerHole> readLinerJobsFile(const std::string& path);

// Load both liner files from a dataset directory.
LinerCorpus loadLinerCorpus(const std::string& dir);
void saveLinerCorpus(const std::string& dir, const LinerCorpus& corpus);

// Directory helpers (default dataset location).
std::string dataPath(const std::string& dir, const std::string& name);

}  // namespace nest
