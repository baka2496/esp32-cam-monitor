#include "gray_image.h"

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
    uint32_t histogram[256] = {};
    for (size_t i = 0; i < length; ++i) ++histogram[image[i]];
    // Ignore the darkest and brightest 2% so one lamp or dead pixel cannot decide the range.
    const uint32_t skip = length / 50;
    int low = 0, high = 255;
    for (uint32_t seen = histogram[0]; seen <= skip && low < 255; seen += histogram[low]) ++low;
    for (uint32_t seen = histogram[255]; seen <= skip && high > 0; seen += histogram[high]) --high;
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
