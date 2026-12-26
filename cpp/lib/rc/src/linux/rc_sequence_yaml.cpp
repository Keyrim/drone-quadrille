#include "rc/linux/rc_sequence_yaml.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/linux/rc_sequence.hpp"
#include "rc/models/rc_channels.hpp"

#include <yaml-cpp/anchor.h>
#include <yaml-cpp/emitterstyle.h>
#include <yaml-cpp/eventhandler.h>
#include <yaml-cpp/mark.h>
#include <yaml-cpp/parser.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace quadrille::rc
{

namespace
{

    /** @brief A stick of the file: its key, its range and the widths it is turned into */
    struct Stick
    {
        std::string_view key;
        std::size_t channel; ///< As numbered on the radio
        double least;
        double most;
        std::uint16_t zeroUs; ///< The width of 0
        std::uint16_t unitUs; ///< What 1 adds to it
    };

    constexpr std::uint16_t HALF_RANGE_US{CHANNEL_MAX_US - CHANNEL_CENTER_US};

    constexpr std::array<Stick, 4> STICKS{{{.key = "roll",
                                            .channel = ROLL_CHANNEL,
                                            .least = -1.0,
                                            .most = 1.0,
                                            .zeroUs = CHANNEL_CENTER_US,
                                            .unitUs = HALF_RANGE_US},
                                           {.key = "pitch",
                                            .channel = PITCH_CHANNEL,
                                            .least = -1.0,
                                            .most = 1.0,
                                            .zeroUs = CHANNEL_CENTER_US,
                                            .unitUs = HALF_RANGE_US},
                                           {.key = "yaw",
                                            .channel = YAW_CHANNEL,
                                            .least = -1.0,
                                            .most = 1.0,
                                            .zeroUs = CHANNEL_CENTER_US,
                                            .unitUs = HALF_RANGE_US},
                                           {.key = "throttle",
                                            .channel = THROTTLE_CHANNEL,
                                            .least = 0.0,
                                            .most = 1.0,
                                            .zeroUs = CHANNEL_MIN_US,
                                            .unitUs = CHANNEL_MAX_US - CHANNEL_MIN_US}}};

    /** @brief The channels before the first step: the sticks at 0, the others at their low end */
    RcChannels channelsAtRest()
    {
        RcChannels channels{};
        channels.fill(CHANNEL_MIN_US);
        for (const Stick &stick : STICKS)
        {
            channels.at(stick.channel - 1) = stick.zeroUs;
        }
        return channels;
    }

    /** @brief Refuse the text for what is at a node: set the error, with its line */
    SequenceResult refuse(SequenceResult result,
                          const YAML::Mark &mark,
                          const std::string &what,
                          std::string &error)
    {
        // Counted from 0 by yaml-cpp, and -1 for a text with nothing in it.
        error = "line " + std::to_string(std::max(mark.line, 0) + 1) + ": " + what;
        return result;
    }

    /** @brief Keeps where a document starts, and nothing of what it holds */
    class DocumentStart final : public YAML::EventHandler
    {
      public:
        /** @return Where the last document handled starts */
        [[nodiscard]] const YAML::Mark &mark() const
        {
            return m_mark;
        }

        void OnDocumentStart(const YAML::Mark &mark) override
        {
            m_mark = mark;
        }

        void OnDocumentEnd() override
        {
        }
        void OnNull(const YAML::Mark & /*mark*/, YAML::anchor_t /*anchor*/) override
        {
        }
        void OnAlias(const YAML::Mark & /*mark*/, YAML::anchor_t /*anchor*/) override
        {
        }
        void OnScalar(const YAML::Mark & /*mark*/,
                      const std::string & /*tag*/,
                      YAML::anchor_t /*anchor*/,
                      const std::string & /*value*/) override
        {
        }
        void OnSequenceStart(const YAML::Mark & /*mark*/,
                             const std::string & /*tag*/,
                             YAML::anchor_t /*anchor*/,
                             YAML::EmitterStyle::value /*style*/) override
        {
        }
        void OnSequenceEnd() override
        {
        }
        void OnMapStart(const YAML::Mark & /*mark*/,
                        const std::string & /*tag*/,
                        YAML::anchor_t /*anchor*/,
                        YAML::EmitterStyle::value /*style*/) override
        {
        }
        void OnMapEnd() override
        {
        }

      private:
        YAML::Mark m_mark;
    };

    /**
     * @brief Where the second document of a text starts, empty or not; empty for a text of one or
     *        none. The calls to yaml-cpp throw.
     * @note Not counted by YAML::LoadAll(), which stops at the first empty document.
     */
    std::optional<YAML::Mark> secondDocumentOf(const std::string &text)
    {
        std::istringstream stream{text};
        YAML::Parser parser{stream};
        DocumentStart start;
        if (parser.HandleNextDocument(start) && parser.HandleNextDocument(start))
        {
            return start.mark();
        }
        return std::nullopt;
    }

    /** @brief Read a number that is the whole of a scalar, within a range */
    template <typename T>
    bool readNumber(const YAML::Node &node, T least, T most, T &number)
    {
        if (!node.IsScalar())
        {
            return false;
        }
        const std::string &text = node.Scalar();
        const char *const end = std::to_address(text.end());
        T value{};
        const std::from_chars_result result = std::from_chars(text.data(), end, value);
        // A range that holds the value, and not one that the value is out of: a NaN is refused.
        if (result.ec != std::errc{} || result.ptr != end || !(value >= least && value <= most))
        {
            return false;
        }
        number = value;
        return true;
    }

    /** @brief Read `true` or `false`, and nothing else */
    bool readBool(const YAML::Node &node, bool &flag)
    {
        if (!node.IsScalar() || (node.Scalar() != "true" && node.Scalar() != "false"))
        {
            return false;
        }
        flag = node.Scalar() == "true";
        return true;
    }

    /** @brief Read `acro` or `angle`, and nothing else */
    bool readMode(const YAML::Node &node, bool &isAngle)
    {
        if (!node.IsScalar() || (node.Scalar() != "acro" && node.Scalar() != "angle"))
        {
            return false;
        }
        isAngle = node.Scalar() == "angle";
        return true;
    }

    /** @brief Read a text */
    bool readText(const YAML::Node &node, std::string &text)
    {
        if (!node.IsScalar())
        {
            return false;
        }
        text = node.Scalar();
        return true;
    }

    /**
     * @brief Give each pair of a map to a reader, and refuse a key written twice
     * @note Pair by pair, as yaml-cpp keeps both of a key written twice, and gives one by its name.
     * @param read Called with the key, its node and the value; gives OK, BAD_KEY for a key it does
     *        not know, or BAD_VALUE
     */
    template <typename Read>
    SequenceResult readPairs(const YAML::Node &map, std::string &error, Read read)
    {
        std::set<std::string> seen;
        for (const auto &pair : map)
        {
            const YAML::Node &node = pair.first;
            if (!node.IsScalar())
            {
                return refuse(SequenceResult::BAD_KEY, node.Mark(), "a key is not a name", error);
            }
            const std::string &key = node.Scalar();
            if (!seen.insert(key).second)
            {
                return refuse(SequenceResult::BAD_KEY,
                              node.Mark(),
                              "'" + key + "' is written twice",
                              error);
            }
            const SequenceResult result = read(key, node, pair.second);
            if (result == SequenceResult::BAD_KEY)
            {
                return refuse(result, node.Mark(), "unknown key '" + key + "'", error);
            }
            if (result == SequenceResult::BAD_VALUE)
            {
                return refuse(result, node.Mark(), "bad value of '" + key + "'", error);
            }
            if (result != SequenceResult::OK)
            {
                return result;
            }
        }
        return SequenceResult::OK;
    }

    /** @brief A step as written, over the channels of the step before */
    struct WrittenStep
    {
        std::string name;
        std::uint32_t ms{0}; ///< 0 when it is not written
        bool ramp{false};
        bool hasName{false};
        RcChannels channels{}; ///< Those it goes to
    };

    /** @brief Read one key of a step */
    SequenceResult readStepKey(const std::string &key, const YAML::Node &value, WrittenStep &step)
    {
        bool isRead = false;
        const auto *const stick = std::ranges::find(STICKS, key, &Stick::key);
        if (stick != STICKS.end())
        {
            double position = 0.0;
            isRead = readNumber(value, stick->least, stick->most, position);
            if (isRead)
            {
                step.channels.at(stick->channel - 1) = static_cast<std::uint16_t>(
                    std::lround(stick->zeroUs + (position * stick->unitUs)));
            }
        }
        else if (key == "name")
        {
            isRead = readText(value, step.name);
            step.hasName = isRead;
        }
        else if (key == "ms")
        {
            isRead = readNumber<std::uint32_t>(value, 1, UINT32_MAX, step.ms);
        }
        else if (key == "arm")
        {
            bool isArmed = false;
            isRead = readBool(value, isArmed);
            step.channels.at(ARM_CHANNEL - 1) = isArmed ? CHANNEL_MAX_US : CHANNEL_MIN_US;
        }
        else if (key == "mode")
        {
            bool isAngle = false;
            isRead = readMode(value, isAngle);
            step.channels.at(MODE_CHANNEL - 1) = isAngle ? CHANNEL_MAX_US : CHANNEL_MIN_US;
        }
        else if (key == "ramp")
        {
            isRead = readBool(value, step.ramp);
        }
        else
        {
            return SequenceResult::BAD_KEY;
        }
        return isRead ? SequenceResult::OK : SequenceResult::BAD_VALUE;
    }

    /**
     * @brief Read a step and add it to the script; the calls to yaml-cpp throw
     * @param channels Those of the end of the step before, set to those of the end of this one
     */
    SequenceResult readStep(const YAML::Node &map,
                            RcChannels &channels,
                            RcSequence &sequence,
                            std::string &error)
    {
        if (!map.IsMap())
        {
            return refuse(SequenceResult::BAD_VALUE,
                          map.Mark(),
                          "a step is not a map of keys to values",
                          error);
        }
        WrittenStep step;
        step.channels = channels;
        const SequenceResult result = readPairs(
            map,
            error,
            [&step](const std::string &key, const YAML::Node & /*node*/, const YAML::Node &value) {
                return readStepKey(key, value, step);
            });
        if (result != SequenceResult::OK)
        {
            return result;
        }
        if (!step.hasName)
        {
            return refuse(SequenceResult::MISSING, map.Mark(), "a step has no 'name'", error);
        }
        if (step.ms == 0)
        {
            return refuse(SequenceResult::MISSING, map.Mark(), "a step has no 'ms'", error);
        }

        // A ramp leaves from where the step before ended; a switch has no way in between.
        RcChannels start = step.channels;
        if (step.ramp)
        {
            start = channels;
            start.at(ARM_CHANNEL - 1) = step.channels.at(ARM_CHANNEL - 1);
            start.at(MODE_CHANNEL - 1) = step.channels.at(MODE_CHANNEL - 1);
        }
        channels = step.channels;
        sequence.steps.push_back({.name = std::move(step.name),
                                  .length = std::chrono::milliseconds{step.ms},
                                  .start = start,
                                  .end = step.channels});
        return SequenceResult::OK;
    }

    /** @brief Read the list of the steps; the calls to yaml-cpp throw */
    SequenceResult readSteps(const YAML::Node &key,
                             const YAML::Node &list,
                             RcSequence &sequence,
                             std::string &error)
    {
        if (!list.IsNull() && !list.IsSequence())
        {
            return refuse(SequenceResult::BAD_VALUE, key.Mark(), "'steps' is not a list", error);
        }
        if (list.size() == 0)
        {
            return refuse(SequenceResult::NO_STEP, key.Mark(), "'steps' holds no step", error);
        }
        RcChannels channels = channelsAtRest();
        for (const auto &step : list)
        {
            const SequenceResult result = readStep(step, channels, sequence, error);
            if (result != SequenceResult::OK)
            {
                return result;
            }
        }
        return SequenceResult::OK;
    }

    /** @brief Read the whole file; the calls to yaml-cpp throw */
    SequenceResult readSequence(const YAML::Node &document,
                                RcSequence &sequence,
                                std::string &error)
    {
        if (!document.IsNull() && !document.IsMap())
        {
            return refuse(SequenceResult::BAD_VALUE,
                          document.Mark(),
                          "the file is not a map of keys to values",
                          error);
        }
        bool hasAbout = false;
        // Kept, and read once the walk of the top is over: a step refused says so itself.
        std::optional<std::pair<YAML::Node, YAML::Node>> steps;
        const SequenceResult result =
            readPairs(document,
                      error,
                      [&](const std::string &key, const YAML::Node &node, const YAML::Node &value) {
                          bool isRead = true;
                          if (key == "about")
                          {
                              isRead = readText(value, sequence.about);
                              hasAbout = isRead;
                          }
                          else if (key == "expect")
                          {
                              isRead = readText(value, sequence.expect);
                          }
                          else if (key == "steps")
                          {
                              steps.emplace(node, value);
                          }
                          else
                          {
                              return SequenceResult::BAD_KEY;
                          }
                          return isRead ? SequenceResult::OK : SequenceResult::BAD_VALUE;
                      });
        if (result != SequenceResult::OK)
        {
            return result;
        }
        if (!hasAbout)
        {
            return refuse(SequenceResult::MISSING, document.Mark(), "no 'about'", error);
        }
        if (!steps)
        {
            return refuse(SequenceResult::MISSING, document.Mark(), "no 'steps'", error);
        }
        return readSteps(steps->first, steps->second, sequence, error);
    }

} // namespace

SequenceResult parseRcSequence(std::string_view text, RcSequence &sequence, std::string &error)
{
    RcSequence parsed;
    // yaml-cpp throws on a text that is not YAML, and on a node read as another type (CPP-5).
    try
    {
        // Looked for first: Load() reads the first document, and drops the others without a word.
        const std::string whole{text};
        if (const std::optional<YAML::Mark> second = secondDocumentOf(whole))
        {
            return refuse(SequenceResult::NOT_YAML,
                          *second,
                          "a second document, and a sequence is one only",
                          error);
        }
        const SequenceResult result = readSequence(YAML::Load(whole), parsed, error);
        if (result != SequenceResult::OK)
        {
            return result;
        }
    }
    catch (const YAML::Exception &exception)
    {
        return refuse(SequenceResult::NOT_YAML,
                      exception.mark,
                      "not YAML: " + exception.msg,
                      error);
    }
    catch (const std::exception &exception)
    {
        return refuse(SequenceResult::NOT_YAML,
                      YAML::Mark{},
                      std::string{"not YAML: "} + exception.what(),
                      error);
    }
    sequence = std::move(parsed);
    return SequenceResult::OK;
}

} // namespace quadrille::rc
