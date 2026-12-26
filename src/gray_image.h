#pragma once

#include <stddef.h>
#include <stdint.h>

// Plain pixel helpers for the person model's input; no hardware, so host checks run them as is.

// Rotate a square grayscale image clockwise in place. degreesCw: 0, 90, 180 or 270.
void rotateSquareGray(uint8_t* image, int side, int degreesCw);

// Stretch a dim or flat image to the brightness range the model was trained on. Without it the
// model scores near-black frames around 0.5 and sensor noise alone can push one past the alert
// threshold. maxGain caps noise amplification. Returns false when the image was left unchanged.
bool stretchGray(uint8_t* image, size_t length, int maxGain);

// True when so little can be seen that the person model would only be guessing: in a dark room with
// one strip of light it scored 0.70-0.76 with nobody there.
bool sceneTooDark(const uint8_t* image, size_t length);

// The model also takes hanging clothes for a person, every time it looks. So the usual view is
// remembered as coarse brightness cells and only a view that differs from it may raise an alert.
constexpr int kSceneGrid = 12;
constexpr int kSceneCells = kSceneGrid * kSceneGrid;

// Average a square image (side a multiple of kSceneGrid) into kSceneCells brightness cells.
void sceneCells(const uint8_t* image, int side, uint8_t* cells);

// Cells that differ after evening out overall brightness, so an exposure change alone counts as 0.
int sceneChangedCells(const uint8_t* now, const uint8_t* before);

class SceneMemory {
public:
    void clear() { known_ = steady_ = 0; }
    bool empty() const { return known_ == 0; }
    // Compare with the remembered views without learning anything.
    bool changed(const uint8_t* cells) const { return match(cells) < 0; }
    // Same, and learn: a new view that holds still for kSettleFrames looks becomes a usual one.
    // The very first view is taken as usual, so switching detection on does not alert by itself.
    bool observe(const uint8_t* cells);

private:
    static constexpr int kViews = 4;  // lamp on, daylight, ... each looks different
    static constexpr int kSettleFrames = 3;
    int match(const uint8_t* cells) const;
    void remember(int slot, const uint8_t* cells);
    uint8_t views_[kViews][kSceneCells] = {};  // most recently seen first
    uint8_t last_[kSceneCells] = {};
    int known_ = 0;
    int steady_ = 0;
};
