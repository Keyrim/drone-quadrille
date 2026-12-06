#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/abs_log_sink.hpp"

#include <gtest/gtest.h>

#include <sys/types.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <cstdio>
#include <set>
#include <sstream>
#include <string>
#include <thread>

namespace quadrille::diag
{
namespace
{

    /** @brief Moves the standard output to a pipe for each test, and reads it back */
    class StdoutLogSinkTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_EQ(std::fflush(stdout), 0);
            ASSERT_EQ(::pipe(m_pipe.data()), 0);
            m_stdout = ::dup(STDOUT_FILENO);
            ASSERT_NE(m_stdout, -1);
            ASSERT_NE(::dup2(m_pipe[1], STDOUT_FILENO), -1);
            ASSERT_EQ(::close(m_pipe[1]), 0);
        }

        void TearDown() override
        {
            restoreStdout();
            ::close(m_pipe[0]);
        }

        /** @brief Put the standard output back; the pipe then ends */
        void restoreStdout()
        {
            if (m_stdout != -1)
            {
                ::dup2(m_stdout, STDOUT_FILENO);
                ::close(m_stdout);
                m_stdout = -1;
            }
        }

        /** @brief Read all that went to the standard output */
        [[nodiscard]] std::string readAll()
        {
            restoreStdout();
            constexpr std::size_t READ_SIZE = 4096;
            std::string text;
            std::array<char, READ_SIZE> buffer{};
            for (;;)
            {
                const ssize_t size = ::read(m_pipe[0], buffer.data(), buffer.size());
                if (size <= 0)
                {
                    return text;
                }
                text.append(buffer.data(), static_cast<std::size_t>(size));
            }
        }

        StdoutLogSink m_sink;

      private:
        std::array<int, 2> m_pipe{-1, -1};
        int m_stdout{-1};
    };

    TEST_F(StdoutLogSinkTest, ItStarts)
    {
        EXPECT_EQ(m_sink.start(), AbsLogSink::StartResult::OK);
    }

    TEST_F(StdoutLogSinkTest, ALineReachesTheStandardOutput)
    {
        m_sink.write("a line\n");

        EXPECT_EQ(readAll(), "a line\n");
    }

    TEST_F(StdoutLogSinkTest, LinesFromTwoThreadsDoNotMix)
    {
        constexpr int LINES = 200;
        std::set<std::string> sent;
        for (int thread = 0; thread < 2; ++thread)
        {
            for (int i = 0; i < LINES; ++i)
            {
                sent.insert("thread " + std::to_string(thread) + " line " + std::to_string(i));
            }
        }
        const auto writeLines = [this](int thread) {
            for (int i = 0; i < LINES; ++i)
            {
                const std::string line =
                    "thread " + std::to_string(thread) + " line " + std::to_string(i) + "\n";
                m_sink.write(line);
            }
        };

        std::thread first{writeLines, 0};
        std::thread second{writeLines, 1};
        first.join();
        second.join();

        std::istringstream text{readAll()};
        std::set<std::string> received;
        std::string line;
        int count = 0;
        while (std::getline(text, line))
        {
            received.insert(line);
            ++count;
        }
        EXPECT_EQ(count, 2 * LINES);
        EXPECT_EQ(received, sent);
    }

} // namespace
} // namespace quadrille::diag
