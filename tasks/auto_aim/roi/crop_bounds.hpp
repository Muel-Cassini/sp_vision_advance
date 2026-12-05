#ifndef AUTO_AIM__ROI__CROP_BOUNDS_HPP
#define AUTO_AIM__ROI__CROP_BOUNDS_HPP
#include <algorithm>
#include <optional>
#include "types.hpp"

namespace auto_aim::roi
{
// Expand an already clipped half-open window, translating into the image at
// edges. Retain the entire input window and exact odd minimum dimensions.
inline std::optional<CropRect> fit_minimum_crop(
  CropRect crop, ImageSize image, ImageSize minimum)
{
  if (minimum.width <= 0 || minimum.height <= 0 ||
      image.width < minimum.width || image.height < minimum.height ||
      crop.width <= 0 || crop.height <= 0 || crop.width > image.width || crop.height > image.height ||
      crop.x < 0 || crop.y < 0 || crop.x > image.width - crop.width ||
      crop.y > image.height - crop.height) return std::nullopt;
  const int width = std::max(crop.width, minimum.width);
  const int height = std::max(crop.height, minimum.height);
  const int x = std::clamp(crop.x - (width - crop.width) / 2, 0, image.width - width);
  const int y = std::clamp(crop.y - (height - crop.height) / 2, 0, image.height - height);
  return CropRect{x, y, width, height};
}
}  // namespace auto_aim::roi
#endif
