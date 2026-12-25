#pragma once

// What a program running a station prints. Its reader may be slow, stopped or gone: none of that
// may hold up or end a program that keys a radio (docs/design/app.md, The TNC).

#include <cstddef>
#include <functional>
#include <iosfwd>
#include <memory>
#include <streambuf>
#include <string>
#include <string_view>
#include <utility>

namespace ultra::app {

// Lines written by a thread of its own, in order. say() never waits: past kMostWaiting the oldest
// line goes, and how many went is written once the reader is back.
class LineWriter {
   public:
    static constexpr std::size_t kMostWaiting = 1000;
    // Writes all of it, however long that takes. False: nobody will read any more.
    using Write = std::function<bool(std::string_view)>;

    explicit LineWriter(Write write);
    // Waits a second at most for what is still to be written, and leaves the rest.
    ~LineWriter();
    LineWriter(const LineWriter&) = delete;
    LineWriter& operator=(const LineWriter&) = delete;

    void say(std::string line);

   private:
    struct Shared;
    std::shared_ptr<Shared> shared_;  // the thread's too, which may outlive this
};

// While it lives, std::cout and std::cerr write through a LineWriter each, whole lines alone. For
// a program's one frontend thread. A reader that is gone is no signal any more, from here on.
class ProgramOutput {
   public:
    ProgramOutput();
    ~ProgramOutput();
    ProgramOutput(const ProgramOutput&) = delete;
    ProgramOutput& operator=(const ProgramOutput&) = delete;

   private:
    class Lines final : public std::streambuf {
       public:
        explicit Lines(LineWriter::Write write) : writer_(std::move(write)) {}

       private:
        int_type overflow(int_type c) override;
        std::streamsize xsputn(const char* text, std::streamsize count) override;
        void take(std::string_view text);

        LineWriter writer_;
        std::string line_;
    };

    Lines out_;
    Lines err_;
    std::streambuf* former_out_;
    std::streambuf* former_err_;
};

}  // namespace ultra::app
