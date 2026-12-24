#include "app/gui/window.hpp"

#include <SDL.h>
#include <algorithm>
#include <imgui.h>
#include <imgui_impl_sdl2.h>
#include <imgui_impl_sdlrenderer2.h>
#include <utility>

#include "app/files.hpp"
#include "app/gui/style.hpp"
#include "app/gui/view.hpp"

namespace ultra::app::gui {

namespace {

// At rest a frame every 40 ms, as often as a station needs a look (StationController::update);
// under the operator's hand at most one every 16.
constexpr int kRestMs = 40;
constexpr std::uint64_t kLeastMs = 16;

constexpr int kLeastWidth = 1000;
constexpr int kLeastHeight = 640;

}  // namespace

struct Window::Impl {
    SDL_Window* window = nullptr;
    SDL_Renderer* renderer = nullptr;
    ImGuiContext* imgui = nullptr;
    std::uint64_t drawn_ms = 0;
    bool awake = false;

    Impl() = default;
    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;
    ~Impl() {
        if (imgui != nullptr) {
            ImGui_ImplSDLRenderer2_Shutdown();
            ImGui_ImplSDL2_Shutdown();
            ImGui::DestroyContext(imgui);
        }
        if (renderer != nullptr) SDL_DestroyRenderer(renderer);
        if (window != nullptr) SDL_DestroyWindow(window);
        SDL_Quit();
    }

    bool open(Canvas canvas, bool shown);
};

bool Window::Impl::open(Canvas canvas, bool shown) {
    SDL_SetMainReady();
    SDL_SetHint(SDL_HINT_WINDOWS_DPI_AWARENESS, "permonitorv2");
    if (!shown) SDL_SetHint(SDL_HINT_VIDEODRIVER, "dummy");
    if (SDL_Init(SDL_INIT_VIDEO) != 0) return false;
    SDL_EnableScreenSaver();
    if (shown) canvas.scale = ImGui_ImplSDL2_GetContentScaleForDisplay(0);
    const auto scaled = [&canvas](int length) {
        return static_cast<int>(static_cast<float>(length) * canvas.scale);
    };
    window = SDL_CreateWindow("Ultra", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                              scaled(canvas.width), scaled(canvas.height),
                              SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    if (window == nullptr) return false;
    SDL_SetWindowMinimumSize(window, scaled(kLeastWidth), scaled(kLeastHeight));
    // No wait for the display's refresh: a sleeping display never refreshes.
    renderer = SDL_CreateRenderer(window, -1, shown ? 0 : SDL_RENDERER_SOFTWARE);
    if (renderer == nullptr) return false;
    imgui = ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // no file but the settings
    io.LogFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.Fonts->AddFontDefaultVector();
    setStyle(canvas.scale);
    return ImGui_ImplSDL2_InitForSDLRenderer(window, renderer) &&
           ImGui_ImplSDLRenderer2_Init(renderer);
}

Window::Window(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Window::~Window() = default;

std::unique_ptr<Window> Window::open(std::string& error) {
    return open(Canvas{}, true, error);
}

std::unique_ptr<Window> Window::open(const Canvas& canvas, std::string& error) {
    return open(canvas, false, error);
}

std::unique_ptr<Window> Window::open(const Canvas& canvas, bool shown, std::string& error) {
    auto impl = std::make_unique<Impl>();
    if (!impl->open(canvas, shown)) {
        error = std::string("no window can be opened: ") + SDL_GetError();
        return nullptr;
    }
    return std::unique_ptr<Window>(new Window(std::move(impl)));
}

bool Window::listen(View& view) {
    const std::uint64_t since = SDL_GetTicks64() - impl_->drawn_ms;
    if (since < kLeastMs) SDL_Delay(static_cast<std::uint32_t>(kLeastMs - since));
    bool closed = false;
    SDL_Event event;
    for (int more = SDL_WaitEventTimeout(&event, kRestMs); more != 0;
         more = SDL_PollEvent(&event)) {
        ImGui_ImplSDL2_ProcessEvent(&event);
        if (event.type == SDL_QUIT) closed = true;
        if (event.type == SDL_DROPFILE) {
            view.dropped(event.drop.file);
            SDL_free(event.drop.file);
        }
    }
    return closed;
}

void Window::draw(View& view) {
    impl_->drawn_ms = SDL_GetTicks64();
    constexpr std::uint32_t kUnseen = SDL_WINDOW_HIDDEN | SDL_WINDOW_MINIMIZED;
    if ((SDL_GetWindowFlags(impl_->window) & kUnseen) != 0) return;
    ImGui_ImplSDLRenderer2_NewFrame();
    ImGui_ImplSDL2_NewFrame();
    ImGui::NewFrame();
    view.draw(impl_->renderer);
    ImGui::Render();
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    SDL_RenderSetScale(impl_->renderer, scale.x, scale.y);
    SDL_SetRenderDrawColor(impl_->renderer, 0, 0, 0, 255);
    SDL_RenderClear(impl_->renderer);
    ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), impl_->renderer);
    SDL_RenderPresent(impl_->renderer);
}

void Window::keepAwake(bool awake) {
    if (std::exchange(impl_->awake, awake) == awake) return;
    if (awake)
        SDL_DisableScreenSaver();
    else
        SDL_EnableScreenSaver();
}

bool Window::savePicture(const std::filesystem::path& file) const {
    SDL_Surface* const surface = SDL_GetWindowSurface(impl_->window);
    return surface != nullptr && SDL_SaveBMP(surface, pathText(file).c_str()) == 0;
}

}  // namespace ultra::app::gui
