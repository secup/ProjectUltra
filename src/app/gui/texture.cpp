#include "app/gui/texture.hpp"

#include <SDL.h>
#include <cmath>

namespace ultra::app::gui {

void DestroyTexture::operator()(SDL_Texture* texture) const {
    SDL_DestroyTexture(texture);
}

Texture makeTexture(SDL_Renderer* renderer, int width, int height) {
    Texture texture(SDL_CreateTexture(renderer, SDL_PIXELFORMAT_RGBA32, SDL_TEXTUREACCESS_STREAMING,
                                      width, height));
    if (texture) SDL_SetTextureScaleMode(texture.get(), SDL_ScaleModeLinear);
    return texture;
}

void paintRows(SDL_Texture& texture, int top, int width, std::span<const Rgba> pixels) {
    const SDL_Rect place{0, top, width, static_cast<int>(pixels.size()) / width};
    SDL_UpdateTexture(&texture, &place, pixels.data(), width * static_cast<int>(sizeof(Rgba)));
}

float wholePixels(float length, float per_point) {
    return std::floor(length * per_point) / per_point;
}

}  // namespace ultra::app::gui
