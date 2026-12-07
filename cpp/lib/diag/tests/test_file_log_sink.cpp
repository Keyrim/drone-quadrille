#include "diag/linux/file_log_sink.hpp"
#include "diag/services/abs_log_sink.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace quadrille::diag
{
namespace
{

    /** @brief Read the whole file */
    std::string readAll(const std::filesystem::path &path)
    {
        std::ifstream file{path};
        return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
    }

    class FileLogSinkTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            m_folder =
                std::filesystem::temp_directory_path() /
                ("quadrille-file-log-sink-" +
                 std::string{::testing::UnitTest::GetInstance()->current_test_info()->name()});
            std::filesystem::remove_all(m_folder);
            ASSERT_TRUE(std::filesystem::create_directories(m_folder));
        }

        void TearDown() override
        {
            std::filesystem::remove_all(m_folder);
        }

        std::filesystem::path m_folder;
    };

    TEST_F(FileLogSinkTest, AppendsEachLine)
    {
        const std::filesystem::path path = m_folder / "log.txt";
        {
            FileLogSink sink{path.string()};
            ASSERT_EQ(sink.start(), AbsLogSink::StartResult::OK);
            sink.write("one\n");
            sink.write("two\n");
        }
        {
            FileLogSink sink{path.string()};
            ASSERT_EQ(sink.start(), AbsLogSink::StartResult::OK);
            sink.write("three\n");
            sink.write("four\n");
        }

        EXPECT_EQ(readAll(path), "one\ntwo\nthree\nfour\n");
    }

    TEST_F(FileLogSinkTest, FailsToStartInAMissingFolder)
    {
        FileLogSink sink{(m_folder / "missing" / "log.txt").string()};

        EXPECT_EQ(sink.start(), AbsLogSink::StartResult::NO_OUTPUT);
    }

} // namespace
} // namespace quadrille::diag
