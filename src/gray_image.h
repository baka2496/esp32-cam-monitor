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
