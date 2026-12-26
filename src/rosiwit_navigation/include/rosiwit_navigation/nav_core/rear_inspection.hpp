#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rosiwit_navigation { namespace core {

// Semantic BEV input only. A zero-filled, ambiguous or occluded tile must
// never authorize a clean confirmation. Prefer water over a dirt retry.
struct FloorLabel { double column, row; int code; };

inline std::vector<FloorLabel> sampleFloorLabels(const std::vector<uint8_t> & pixels,
    size_t width, size_t height, size_t stride, size_t tile)
{
  std::vector<FloorLabel> labels;
  if (!width || !height || width>4096 || height>4096 || !tile || tile>256 ||
      stride<width || pixels.size()/stride<height) return labels;
  for (size_t y=0; y<height; y+=tile) {
    for (size_t x=0; x<width; x+=tile) {
      const size_t y1=std::min(height,y+tile), x1=std::min(width,x+tile);
      size_t count[4]{};
      for (size_t r=y;r<y1;++r) for (size_t c=x;c<x1;++c) {
        const auto p=pixels[r*stride+c];
        ++count[p<=3 ? p : 0];
      }
      const size_t area=(x1-x)*(y1-y);
      const int code = count[2]*2>=area ? 2 :
        (!count[2] && count[1]*2>area ? 1 : count[3]==area ? 0 : -1);
      if (code>=0) labels.push_back({.5*(x+x1-1),.5*(y+y1-1),code});
    }
  }
  return labels;
}

// Candidates only. Input is a calibrated, bird's-eye mono8 crop behind the
// recovery blade, with image rows parallel to the direction of travel.
struct FloorCandidate {
  double column, row;
  bool streak;
};

inline std::vector<FloorCandidate> inspectFloor(
    const std::vector<uint8_t> & pixels, size_t width, size_t height, size_t stride,
    int contrast, size_t min_area)
{
  std::vector<FloorCandidate> result;
  if (width < 12 || height < 12 || stride < width || height > pixels.size()/stride ||
      width > 1024 || height > 1024 || contrast < 1 || contrast > 255 || !min_area) return result;
  const size_t margin = std::max<size_t>(3, width/10);
  std::vector<uint8_t> mask(width*height);
  // Require contrast against both sides to suppress illumination gradients.
  for (size_t y=0; y<height; ++y) {
    for (size_t x=margin; x+margin<width; ++x) {
      const auto i = y*stride+x;
      const int left = int(pixels[i])-pixels[i-margin];
      const int right = int(pixels[i])-pixels[i+margin];
      if (std::min(left,right) >= contrast) mask[y*width+x] = 1;
      if (std::max(left,right) <= -contrast) mask[y*width+x] = 2;
    }
  }
  std::vector<size_t> queue;
  for (size_t i=0; i<mask.size() && result.size()<16; ++i) {
    if (!mask[i]) continue;
    const auto label = mask[i];
    queue.clear();
    auto add = [&](size_t j) {
      if (mask[j] == label) { mask[j]=0; queue.push_back(j); }
    };
    add(i);
    size_t x0=width, x1=0, y0=height, y1=0, sx=0, sy=0;
    for (size_t j=0; j<queue.size(); ++j) {
      const size_t k=queue[j], x=k%width, y=k/width;
      sx+=x; sy+=y;
      x0=std::min(x0,x); x1=std::max(x1,x);
      y0=std::min(y0,y); y1=std::max(y1,y);
      // Mask always excludes both side margins.
      add(k-1); add(k+1);
      if (y) add(k-width);
      if (y+1<height) add(k+width);
    }
    const size_t w=x1-x0+1, h=y1-y0+1;
    if (queue.size()<min_area || 2*queue.size()<w*h) continue;
    const bool streak = h>=4*w && h>=height/3;
    const bool spot = label==2 && h<=2*w && w<=2*h && h<height/3;
    if (streak || spot)
      result.push_back({double(sx)/queue.size(),double(sy)/queue.size(),streak});
  }
  return result;
}
}}
