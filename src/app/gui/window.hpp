#pragma once

// The window on the screen, and the pace it draws at. It never waits for the display: a station
// behind a hidden or sleeping one is looked after just the same.

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "app/gui/frame.hpp"

namespace ultra::app::gui {

class View;

// A window drawn in memory, that touches no display: a test's.
struct Canvas {
    int width = 1180;
    int height = 860;
    float scale = 1.0F;  // the display's: the picture is this much larger each way
};

class Window {
   public:
    // None, and `error`, when the system gives no window.
    static std::unique_ptr<Window> open(std::string& error);
    static std::unique_ptr<Window> open(const Canvas& canvas, std::string& error);
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    // Waits a little for the operator, then hands the view what they did. True when they closed
    // the window.
    bool listen(View& view);
    // Draws a frame, unless nobody can see it.
    void draw(View& view);
    // The same, and what the renderer then holds; none, and `error`, when it gives nothing back.
    std::optional<Frame> drawAndRead(View& view, std::string& error);
    // Keeps this computer from falling asleep, or lets it.
    void keepAwake(bool awake);
    // The last frame drawn, as a BMP; a canvas's alone.
    bool savePicture(const std::filesystem::path& file) const;

   private:
    struct Impl;
    bool seen() const;
    void render(View& view);
    static std::unique_ptr<Window> open(const Canvas& canvas, bool shown, std::string& error);
    explicit Window(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::app::gui
