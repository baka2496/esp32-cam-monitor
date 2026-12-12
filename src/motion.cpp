#include "motion.h"
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "esp_jpg_decode.h"

namespace {
constexpr int kMaxDecodedWidth = 200;   // UXGA / 8
constexpr int kMaxDecodedHeight = 150;

struct DecodeContext {
    const uint8_t* jpeg;
    size_t length;
    uint8_t* luma;
    int width;
    int height;
};

size_t readJpeg(void* arg, size_t index, uint8_t* buffer, size_t length) {
    const DecodeContext& context = *(DecodeContext*)arg;
    if (index > context.length) return 0;
    if (length > context.length - index) length = context.length - index;
    if (buffer) memcpy(buffer, context.jpeg + index, length);
    return length;
}

bool writeLuma(void* arg, uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t* data) {
    if (!data) return true;
    DecodeContext& context = *(DecodeContext*)arg;
    for (int row = 0; row < height; ++row) {
        const int targetY = y + row;
        if (targetY >= kMaxDecodedHeight) break;
        for (int column = 0; column < width; ++column) {
            const int targetX = x + column;
            if (targetX >= kMaxDecodedWidth) break;
            const uint8_t* rgb = data + ((size_t)row * width + column) * 3;
            context.luma[targetY * kMaxDecodedWidth + targetX] =
                (uint8_t)((rgb[0] * 77 + rgb[1] * 150 + rgb[2] * 29) >> 8);
        }
    }
    if (x + width > context.width) context.width = x + width;
    if (y + height > context.height) context.height = y + height;
    return true;
}
}  // namespace

void motionGridFromLuma(const uint8_t* luma, int width, int height, MotionGrid& grid) {
    grid = MotionGrid();
    if (!luma || width < kMotionCols || height < kMotionRows) return;
    uint32_t sum[kMotionCells] = {};
    uint16_t count[kMotionCells] = {};
    for (int y = 0; y < height; ++y) {
        const int row = y * kMotionRows / height;
        for (int x = 0; x < width; ++x) {
            const int cell = row * kMotionCols + x * kMotionCols / width;
            sum[cell] += luma[(size_t)y * width + x];
            ++count[cell];
        }
    }
    for (int i = 0; i < kMotionCells; ++i) grid.luma[i] = (uint8_t)(sum[i] / count[i]);
    grid.valid = true;
}

bool motionGridFromJpeg(const uint8_t* jpeg, size_t length, MotionGrid& grid) {
    grid = MotionGrid();
    if (!jpeg || length < 4) return false;
    DecodeContext context = {jpeg, length, nullptr, 0, 0};
    context.luma = (uint8_t*)ps_realloc(nullptr, (size_t)kMaxDecodedWidth * kMaxDecodedHeight);
    if (!context.luma) return false;
    bool ok = esp_jpg_decode(length, JPG_SCALE_8X, readJpeg, writeLuma, &context) == ESP_OK;
    if (context.width > kMaxDecodedWidth) context.width = kMaxDecodedWidth;
    if (context.height > kMaxDecodedHeight) context.height = kMaxDecodedHeight;
    ok = ok && context.width >= kMotionCols && context.height >= kMotionRows;
    if (ok) {
        // Repack rows tightly, then bin.
        for (int y = 1; y < context.height; ++y)
            memmove(context.luma + (size_t)y * context.width,
                    context.luma + (size_t)y * kMaxDecodedWidth, context.width);
        motionGridFromLuma(context.luma, context.width, context.height, grid);
    }
    free(context.luma);
    return ok && grid.valid;
}

void MotionDetector::reset() {
    reference_ = MotionGrid();
    hits_ = 0;
    lastSampleMs_ = 0;
}

MotionResult MotionDetector::update(const MotionGrid& grid, int minAreaPct, unsigned long nowMs) {
    MotionResult result;
    if (!grid.valid) return result;
    if (reference_.valid && nowMs - lastSampleMs_ > kMotionGapResetMs) {
        reference_ = MotionGrid();  // camera was busy elsewhere; old frame may be another mode
        hits_ = 0;
    }
    lastSampleMs_ = nowMs;
    if (!reference_.valid) {
        reference_ = grid;
        return result;
    }
    // Median of signed differences = whole-frame brightness shift.
    int histogram[511] = {};
    for (int i = 0; i < kMotionCells; ++i) ++histogram[grid.luma[i] - reference_.luma[i] + 255];
    int shift = 0;
    for (int value = 0, seen = 0; value < 511; ++value) {
        seen += histogram[value];
        if (seen * 2 >= kMotionCells) { shift = value - 255; break; }
    }
    // When overall brightness shifts (auto-exposure / screen reflection), dark areas
    // stay near 0 while bright walls shift more; scale the per-cell threshold by |shift|
    // so multiplicative exposure changes never trigger false alerts on dark borders.
    const int absShift = shift < 0 ? -shift : shift;
    const int cellThreshold = kMotionCellDelta + absShift;
    for (int i = 0; i < kMotionCells; ++i) {
        const int delta = grid.luma[i] - reference_.luma[i] - shift;
        if (delta > cellThreshold || delta < -cellThreshold) ++result.changedCells;
    }
    result.changedPct = result.changedCells * 100 / kMotionCells;
    if (minAreaPct < 1) minAreaPct = 1;
    result.candidate = result.changedCells * 100 >= minAreaPct * kMotionCells &&
                       result.changedPct <= kMotionMaxAreaPct;
    hits_ = result.candidate ? hits_ + 1 : 0;
    if (hits_ >= kMotionConfirmSamples) {
        result.triggered = true;
        hits_ = 0;
    }
    reference_ = grid;
    return result;
}
