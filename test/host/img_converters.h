#pragma once
#include "esp_camera.h"
#include <vector>
using jpg_out_cb = size_t (*)(void*,size_t,const void*,size_t);
// Records the pixels handed to the encoder and emits a small, well-formed JPEG in two chunks.
inline std::vector<uint8_t> encodedPixels;
inline size_t encodedWidth=0, encodedHeight=0;
inline bool failJpegEncode=false;
inline bool fmt2jpg_cb(uint8_t* pixels,size_t length,uint16_t width,uint16_t height,pixformat_t format,
                       uint8_t,jpg_out_cb write,void* context) {
    if(failJpegEncode || format!=PIXFORMAT_RGB888 || length!=size_t(width)*height*3) return false;
    encodedPixels.assign(pixels,pixels+length); encodedWidth=width; encodedHeight=height;
    const uint8_t start[]={0xFF,0xD8,'U','P'}, end[]={'!',0xFF,0xD9};
    write(context,0,start,sizeof(start)); write(context,sizeof(start),end,sizeof(end));
    write(context,sizeof(start)+sizeof(end),nullptr,0);
    return true;
}
