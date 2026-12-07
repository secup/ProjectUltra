#pragma once

// The Monitor window's "Save log": one text file, written on a thread of its own, so the render loop
// (it feeds the receiver: it never waits, BUG-GUI-DISPLAY-SLEEP-STALL) never waits on a disk
// (2026-12-07). One save at a time; the window takes the result with poll() once it is done.
// No ImGui: CTest drives it (MonitorTraffic).

#include <atomic>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace ultra {
namespace gui {

class MonitorLogFile {
public:
    struct Result {
        bool ok = false;
        std::string path;   // the file (written, or the one that could not be)
        std::string error;  // why not (ok false)
    };

    MonitorLogFile() = default;
    MonitorLogFile(const MonitorLogFile&) = delete;
    MonitorLogFile& operator=(const MonitorLogFile&) = delete;
    // A save still running finishes (the app is closing: one file's write).
    ~MonitorLogFile() {
        if (thread_.joinable()) thread_.join();
    }

    bool busy() const { return job_ != nullptr && !job_->done.load(std::memory_order_acquire); }

    // Writes `text` to dir/name (dir created if missing) on a thread of its own. False, and nothing
    // started, while the last save runs. Returns at once.
    bool start(const std::string& dir, const std::string& name, std::string text) {
        if (busy()) return false;
        if (thread_.joinable()) thread_.join();  // done: the thread only has to return
        auto job = std::make_shared<Job>();
        job->dir = dir;
        job->name = name;
        job->text = std::move(text);
        job_ = job;
        thread_ = std::thread([job] {
            write(*job);
            job->done.store(true, std::memory_order_release);
        });
        return true;
    }

    // The finished save's result, once; nothing while it runs (never waits on the write).
    std::optional<Result> poll() {
        if (job_ == nullptr || !job_->done.load(std::memory_order_acquire)) return std::nullopt;
        if (thread_.joinable()) thread_.join();  // its write is done: the thread only has to return
        Result r = std::move(job_->result);
        job_.reset();
        return r;
    }

private:
    struct Job {
        std::string dir;
        std::string name;
        std::string text;
        Result result;
        std::atomic<bool> done{false};
    };

    static void write(Job& job) {
        namespace fs = std::filesystem;
        const fs::path dir = job.dir.empty() ? fs::path(".") : fs::path(job.dir);
        std::error_code ec;
        fs::create_directories(dir, ec);  // already there: no error, nothing to do
        const fs::path path = dir / job.name;
        job.result.path = path.string();
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        if (!out) {
            job.result.error = "cannot open the file" + (ec ? " (" + ec.message() + ")" : std::string());
            return;
        }
        out.write(job.text.data(), static_cast<std::streamsize>(job.text.size()));
        out.close();
        if (!out) {
            job.result.error = "the write failed";
            return;
        }
        job.result.ok = true;
    }

    std::shared_ptr<Job> job_;
    std::thread thread_;
};

}  // namespace gui
}  // namespace ultra
