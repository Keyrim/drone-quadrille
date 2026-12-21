#pragma once

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <cstdint>
#include <deque>
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A writer for the tests: keeps what it is given, and answers what the test sets */
class RecordingWriter final : public AbsTelemetryWriter
{
  public:
    /** @brief The rates a configuration applied */
    using Rates = std::pair<std::uint32_t, std::vector<std::uint16_t>>;

    [[nodiscard]] WriteResult open(const StartInfo &start) override
    {
        opened.push_back(start);
        return openResult;
    }

    void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override
    {
        configs.emplace_back(config,
                             std::vector<std::uint16_t>{appliedHz.begin(), appliedHz.end()});
    }

    [[nodiscard]] WriteResult write(const GroundRow &row) override
    {
        rows.push_back(row);
        return writeResult;
    }

    void close() override
    {
        ++closes;
    }

    WriteResult openResult{WriteResult::OK};  ///< What open() returns
    WriteResult writeResult{WriteResult::OK}; ///< What write() returns
    std::vector<StartInfo> opened;            ///< The starts opened, in order
    std::vector<Rates> configs;               ///< The configurations given, in order
    std::vector<GroundRow> rows;              ///< The rows written, in order
    int closes{0};                            ///< The calls of close()
};

/**
 * @brief A factory for the tests: each writer it makes is kept, and stays readable after the
 *        receiver that owns it is gone
 */
class RecordingWriterFactory final : public AbsTelemetryWriterFactory
{
  public:
    [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override
    {
        writers.emplace_back();
        return std::make_unique<Forward>(writers.back());
    }

    std::deque<RecordingWriter> writers; ///< The writers made, in order

  private:
    /** @brief The writer a receiver owns: it hands every call to the one the factory keeps */
    class Forward final : public AbsTelemetryWriter
    {
      public:
        explicit Forward(RecordingWriter &target)
            : m_target(target)
        {
        }

        [[nodiscard]] WriteResult open(const StartInfo &start) override
        {
            return m_target.open(start);
        }

        void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override
        {
            m_target.onConfig(config, appliedHz);
        }

        [[nodiscard]] WriteResult write(const GroundRow &row) override
        {
            return m_target.write(row);
        }

        void close() override
        {
            m_target.close();
        }

      private:
        RecordingWriter &m_target;
    };
};

} // namespace quadrille::telemetry
