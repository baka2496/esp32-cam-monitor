#pragma once
#include "esp_camera.h"
#include <array>
#include <vector>
enum jpg_scale_t { JPG_SCALE_NONE, JPG_SCALE_8X };
using jpg_reader_cb = size_t (*)(void*,size_t,uint8_t*,size_t);
using jpg_writer_cb = bool (*)(void*,uint16_t,uint16_t,uint16_t,uint16_t,uint8_t*);
inline bool failJpegDecode=false, alternatingJpegLight=false;
inline size_t jpegSampleIndex=0;
inline size_t mockJpegWidth=0, mockJpegHeight=0;
inline bool failFullDecode=false;
// Full decode: every source pixel is unique (R=x, G=y, B=high bits), delivered in 16x8 RGB tiles.
inline std::array<uint8_t,3> mockJpegPixel(size_t x,size_t y) {
    return {uint8_t(x),uint8_t(y),uint8_t((x>>8)|((y>>8)<<4))};
}
inline esp_err_t decodeMockJpeg(jpg_writer_cb write,void* context) {
    if(failFullDecode) return -1;
    write(context,0,0,mockJpegWidth,mockJpegHeight,nullptr);
    std::vector<uint8_t> tile;
    for(size_t y=0;y<mockJpegHeight;y+=8) for(size_t x=0;x<mockJpegWidth;x+=16) {
        const size_t w=std::min<size_t>(16,mockJpegWidth-x), h=std::min<size_t>(8,mockJpegHeight-y);
        tile.clear();
        for(size_t row=0;row<h;++row) for(size_t column=0;column<w;++column)
            for(uint8_t channel:mockJpegPixel(x+column,y+row)) tile.push_back(channel);
        if(!write(context,x,y,w,h,tile.data())) return -1;
    }
    write(context,mockJpegWidth,mockJpegHeight,mockJpegWidth,mockJpegHeight,nullptr);
    return ESP_OK;
}
inline std::vector<std::array<uint8_t,3>> jpegLightSequence;
inline std::array<uint8_t,3> lastJpegLight;
inline esp_err_t esp_jpg_decode(size_t length,jpg_scale_t scale,jpg_reader_cb read,jpg_writer_cb write,void* context) {
    if(scale==JPG_SCALE_NONE) return decodeMockJpeg(write,context);
    if(failJpegDecode) return -1;
    uint8_t buffer[4];
    if(read(context,0,buffer,4)!=4 || read(context,length+1,nullptr,4)!=0) return -1;
    lastJpegLight={100,100,100};
    if(alternatingJpegLight) lastJpegLight.fill(jpegSampleIndex%2?180:20);
    else if(!jpegLightSequence.empty()) lastJpegLight=jpegLightSequence[std::min(jpegSampleIndex,jpegLightSequence.size()-1)];
    ++jpegSampleIndex;
    return write(context,0,0,1,1,lastJpegLight.data())?ESP_OK:-1;
}
