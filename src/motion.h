#pragma once

#include <stddef.h>
#include <stdint.h>

// Motion = enough of a 16x12 brightness grid changes between samples about 1 s apart.
// Each cell averages many 1/8-scale JPEG DC values, so sensor noise at high gain
// mostly cancels out; a whole-frame brightness shift (auto exposure, lights) is
// subtracted first and never counts as motion on its own.
constexpr int kMotionCols = 16;
constexpr int kMotionRows = 12;
constexpr int kMotionCells = kMotionCols * kMotionRows;
constexpr int kMotionCellDelta = 20;          // per-cell luma change (0..255) after shift removal
constexpr int kMotionMaxAreaPct = 60;         // more than this changed = lighting/exposure, not a person
constexpr int kMotionConfirmSamples = 2;      // consecutive hits before alerting
constexpr unsigned long kMotionSampleMs = 1000;
constexpr unsigned long kMotionGapResetMs = 3000;  // older reference frames are not comparable

struct MotionGrid {
    uint8_t luma[kMotionCells] = {};
    bool valid = false;
};

struct MotionResult {
    int changedCells = 0;
    int changedPct = 0;
    bool candidate = false;   // this sample alone looks like motion
    bool triggered = false;   // confirmed over kMotionConfirmSamples samples
};

// Decodes a JPEG at 1/8 scale (no full-size RGB buffer) into a grid.
bool motionGridFromJpeg(const uint8_t* jpeg, size_t length, MotionGrid& grid);
// Bins an 8-bit luma image of any size into a grid (used by the decoder and tests).
void motionGridFromLuma(const uint8_t* luma, int width, int height, MotionGrid& grid);

class MotionDetector {
public:
    void reset();
    // minAreaPct: share of cells (1..50) that must change. Call about once per second.
    MotionResult update(const MotionGrid& grid, int minAreaPct, unsigned long nowMs);
    bool hasReference() const { return reference_.valid; }

private:
    MotionGrid reference_;
    int hits_ = 0;
    unsigned long lastSampleMs_ = 0;
};
