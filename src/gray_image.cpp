#include "gray_image.h"

#include <algorithm>
#include <stdlib.h>
#include <string.h>

namespace {
// Measured on photos: 19-23 in the dark room that raised false alerts, 110 and up once lit.
constexpr int kMinSceneRange = 32;
// Photos of a still room differ in at most 1 cell; a person-sized shape pasted in, usually 9 or more.
constexpr int kMinChangedCells = 3;

// Brightness range without the darkest and brightest 2%, so one lamp or dead pixel cannot decide it.
void trimmedRange(const uint8_t* image, size_t length, int& low, int& high) {
    uint32_t histogram[256] = {};
    for (size_t i = 0; i < length; ++i) ++histogram[image[i]];
    const uint32_t skip = length / 50;
    low = 0;
    high = 255;
    for (uint32_t seen = histogram[0]; seen <= skip && low < 255; seen += histogram[low]) ++low;
    for (uint32_t seen = histogram[255]; seen <= skip && high > 0; seen += histogram[high]) --high;
}
}  // namespace

void rotateSquareGray(uint8_t* image, int side, int degreesCw) {
    if (!image || side < 2) return;
    const int last = side - 1;
    if (degreesCw == 180) {
        for (int i = 0, j = side * side - 1; i < j; ++i, --j) {
            const uint8_t swapped = image[i];
            image[i] = image[j];
            image[j] = swapped;
        }
        return;
    }
    if (degreesCw != 90 && degreesCw != 270) return;
    // Each pixel belongs to a cycle of four positions, so no second buffer is needed.
    for (int y = 0; y < side / 2; ++y) {
        for (int x = 0; x < (side + 1) / 2; ++x) {
            uint8_t& a = image[y * side + x];
            uint8_t& b = image[x * side + (last - y)];
            uint8_t& c = image[(last - y) * side + (last - x)];
            uint8_t& d = image[(last - x) * side + y];
            const uint8_t first = a;
            if (degreesCw == 90) { a = d; d = c; c = b; b = first; }
            else { a = b; b = c; c = d; d = first; }
        }
    }
}

bool stretchGray(uint8_t* image, size_t length, int maxGain) {
    if (!image || length == 0 || maxGain <= 1) return false;
    int low, high;
    trimmedRange(image, length, low, high);
    if (high <= low) return false;
    constexpr int kTargetRange = 220, kFloor = 8;
    int gain = kTargetRange * 256 / (high - low);  // 8.8 fixed point
    if (gain > maxGain * 256) gain = maxGain * 256;
    if (gain <= 256) return false;
    for (size_t i = 0; i < length; ++i) {
        const int value = (image[i] - low) * gain / 256 + kFloor;
        image[i] = value < 0 ? 0 : value > 255 ? 255 : value;
    }
    return true;
}

bool sceneTooDark(const uint8_t* image, size_t length) {
    if (!image || length == 0) return true;
    int low, high;
    trimmedRange(image, length, low, high);
    return high - low < kMinSceneRange;
}

void sceneCells(const uint8_t* image, int side, uint8_t* cells) {
    const int block = side / kSceneGrid;
    for (int cy = 0; cy < kSceneGrid; ++cy) {
        for (int cx = 0; cx < kSceneGrid; ++cx) {
            uint32_t sum = 0;
            for (int y = cy * block; y < (cy + 1) * block; ++y)
                for (int x = cx * block; x < (cx + 1) * block; ++x) sum += image[y * side + x];
            cells[cy * kSceneGrid + cx] = sum / (block * block);
        }
    }
}

int sceneChangedCells(const uint8_t* now, const uint8_t* before) {
    constexpr int kBias = 4;  // keeps near-black cells from producing wild ratios
    // The median ratio is the exposure change: a person covering under half the view cannot move it.
    int ratios[kSceneCells];
    for (int i = 0; i < kSceneCells; ++i) ratios[i] = (now[i] + kBias) * 256 / (before[i] + kBias);
    std::nth_element(ratios, ratios + kSceneCells / 2, ratios + kSceneCells);
    const int gain = ratios[kSceneCells / 2];
    int changed = 0;
    for (int i = 0; i < kSceneCells; ++i) {
        const int expected = (before[i] + kBias) * gain / 256 - kBias;
        if (abs(now[i] - expected) > std::max(8, now[i] / 6)) ++changed;
    }
    return changed;
}

int SceneMemory::match(const uint8_t* cells) const {
    for (int i = 0; i < known_; ++i)
        if (sceneChangedCells(cells, views_[i]) < kMinChangedCells) return i;
    return -1;
}

void SceneMemory::remember(int slot, const uint8_t* cells) {
    memmove(views_[1], views_[0], slot * kSceneCells);
    memcpy(views_[0], cells, kSceneCells);
}

bool SceneMemory::observe(const uint8_t* cells) {
    const int slot = match(cells);
    if (slot >= 0) {
        remember(slot, cells);  // refresh it, so slowly moving daylight stays "usual"
        steady_ = 0;
        return false;
    }
    const bool still = steady_ > 0 && sceneChangedCells(cells, last_) < kMinChangedCells;
    steady_ = still ? steady_ + 1 : 1;
    memcpy(last_, cells, kSceneCells);
    if (known_ > 0 && steady_ < kSettleFrames) return true;
    if (known_ < kViews) ++known_;
    remember(known_ - 1, cells);
    steady_ = 0;
    return false;
}
