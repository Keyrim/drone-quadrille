#include "rc/constants/rc_constants.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/linux/rc_sequence.hpp"
#include "rc/linux/rc_sequence_yaml.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/utilities/rc_scaling.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace quadrille::rc
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the files and
    // the widths they give are the cases themselves

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;

    constexpr std::string_view FOUR_STEPS =
        "about: Arms, rolls, then climbs.\n"
        "expect: >\n"
        "  Arms at once.\n"
        "  Turns around X only.\n"
        "steps:\n"
        "  - {name: waits, ms: 1000}\n"
        "  - {name: arms, ms: 500, arm: true}\n"
        "  - {name: rolls, ms: 400, roll: 0.52, throttle: 0.143}\n"
        "  - {name: ramps, ms: 2000, throttle: 0.25, ramp: true, arm: false}\n";

    /** @brief The sticks and the switch of a frame, in microseconds */
    struct Sticks
    {
        int roll;
        int pitch;
        int throttle;
        int yaw;
        int arm;
    };

    /** @brief Check that the channels after the switch are at their low end */
    void expectOthersAtRest(const RcChannels &channels)
    {
        for (std::size_t i = ARM_CHANNEL; i < channels.size(); ++i)
        {
            EXPECT_EQ(channels.at(i), CHANNEL_MIN_US) << "channel " << i + 1;
        }
    }

    /** @brief Check the sticks and the switch, and that the other channels are at their low end */
    void expectSticks(const RcChannels &channels, const Sticks &sticks)
    {
        EXPECT_EQ(channels.at(ROLL_CHANNEL - 1), sticks.roll);
        EXPECT_EQ(channels.at(PITCH_CHANNEL - 1), sticks.pitch);
        EXPECT_EQ(channels.at(THROTTLE_CHANNEL - 1), sticks.throttle);
        EXPECT_EQ(channels.at(YAW_CHANNEL - 1), sticks.yaw);
        EXPECT_EQ(channels.at(ARM_CHANNEL - 1), sticks.arm);
        expectOthersAtRest(channels);
    }

    /** @brief A whole file of one step, then this from line 4 */
    std::string followedBy(const std::string &rest)
    {
        return "about: a\nsteps:\n  - {name: a, ms: 1}\n" + rest;
    }

    class RcSequenceYaml : public ::testing::Test
    {
      protected:
        SequenceResult parse(std::string_view text)
        {
            return parseRcSequence(text, m_sequence, m_error);
        }

        RcSequence m_sequence;
        std::string m_error;
    };

    TEST_F(RcSequenceYaml, TheTextsAndTheStepsAreRead)
    {
        ASSERT_EQ(parse(FOUR_STEPS), SequenceResult::OK) << m_error;

        EXPECT_EQ(m_sequence.about, "Arms, rolls, then climbs.");
        EXPECT_EQ(m_sequence.expect, "Arms at once. Turns around X only.\n");
        ASSERT_EQ(m_sequence.steps.size(), 4U);
        EXPECT_EQ(m_sequence.steps.at(0).name, "waits");
        EXPECT_EQ(m_sequence.steps.at(0).length, 1000ms);
        EXPECT_EQ(m_sequence.steps.at(3).name, "ramps");
        EXPECT_EQ(m_sequence.steps.at(3).length, 2000ms);
    }

    TEST_F(RcSequenceYaml, ExpectMayBeLeftOut)
    {
        m_sequence.expect = "of the file before";

        ASSERT_EQ(parse("about: a\nsteps:\n  - {name: waits, ms: 4294967295}\n"),
                  SequenceResult::OK)
            << m_error;

        EXPECT_TRUE(m_sequence.expect.empty());
        EXPECT_EQ(m_sequence.steps.at(0).length, std::chrono::milliseconds{4294967295});
    }

    TEST_F(RcSequenceYaml, ADocumentMarkedAtItsStartOrItsEndIsRead)
    {
        for (const std::string &text : {"---\n" + followedBy(""), followedBy("...\n")})
        {
            SCOPED_TRACE(text);

            ASSERT_EQ(parse(text), SequenceResult::OK) << m_error;

            EXPECT_EQ(m_sequence.steps.size(), 1U);
        }
    }

    TEST_F(RcSequenceYaml, AStepKeepsTheValuesOfTheOneBefore)
    {
        ASSERT_EQ(parse(FOUR_STEPS), SequenceResult::OK) << m_error;
        const auto &steps = m_sequence.steps;
        ASSERT_EQ(steps.size(), 4U);

        expectSticks(steps.at(0).start,
                     {.roll = 1500, .pitch = 1500, .throttle = 1000, .yaw = 1500, .arm = 1000});
        EXPECT_EQ(steps.at(0).end, steps.at(0).start);
        expectSticks(steps.at(1).start,
                     {.roll = 1500, .pitch = 1500, .throttle = 1000, .yaw = 1500, .arm = 2000});
        expectSticks(steps.at(2).start,
                     {.roll = 1760, .pitch = 1500, .throttle = 1143, .yaw = 1500, .arm = 2000});
        EXPECT_EQ(steps.at(2).end, steps.at(2).start);
        // The switch at once
        expectSticks(steps.at(3).start,
                     {.roll = 1760, .pitch = 1500, .throttle = 1143, .yaw = 1500, .arm = 1000});
        expectSticks(steps.at(3).end,
                     {.roll = 1760, .pitch = 1500, .throttle = 1250, .yaw = 1500, .arm = 1000});
        EXPECT_EQ(steps.at(3).start.at(13), 1000);
    }

    TEST_F(RcSequenceYaml, AStepAfterARampStartsAtItsEnd)
    {
        ASSERT_EQ(parse("about: a\n"
                        "steps:\n"
                        "  - {name: ramps, ms: 100, pitch: -1, yaw: 1, ramp: true}\n"
                        "  - {name: holds, ms: 100, ramp: false}\n"),
                  SequenceResult::OK)
            << m_error;

        expectSticks(m_sequence.steps.at(0).start,
                     {.roll = 1500, .pitch = 1500, .throttle = 1000, .yaw = 1500, .arm = 1000});
        expectSticks(m_sequence.steps.at(1).start,
                     {.roll = 1500, .pitch = 1000, .throttle = 1000, .yaw = 2000, .arm = 1000});
        EXPECT_EQ(m_sequence.steps.at(1).end, m_sequence.steps.at(1).start);
    }

    /** @brief Check the commands that rc reads in the channels of a step */
    void expectCommands(const RcScriptStep &step, const RcCommands &written)
    {
        const RcCommands commands = scaling::commandsOf(step.start);
        EXPECT_NEAR(commands.roll, written.roll, 0.001F);
        EXPECT_NEAR(commands.pitch, written.pitch, 0.001F);
        EXPECT_NEAR(commands.yaw, written.yaw, 0.001F);
        EXPECT_NEAR(commands.throttle, written.throttle, 0.001F);
        EXPECT_EQ(commands.armed, written.armed);
    }

    TEST_F(RcSequenceYaml, TheModeMovesItsSwitch)
    {
        ASSERT_EQ(parse("about: a\n"
                        "steps:\n"
                        "  - {name: a, ms: 1}\n"
                        "  - {name: b, ms: 1, mode: angle}\n"
                        "  - {name: c, ms: 1, roll: 1}\n"
                        "  - {name: d, ms: 10, mode: acro, roll: 0, ramp: true}\n"),
                  SequenceResult::OK)
            << m_error;
        const auto &steps = m_sequence.steps;
        EXPECT_EQ(steps.at(0).start.at(MODE_CHANNEL - 1), 1000);
        EXPECT_EQ(steps.at(1).start.at(MODE_CHANNEL - 1), 2000);
        EXPECT_EQ(steps.at(2).end.at(MODE_CHANNEL - 1), 2000);
        // At once, while the stick goes in a straight line.
        EXPECT_EQ(steps.at(3).start.at(MODE_CHANNEL - 1), 1000);
        EXPECT_EQ(steps.at(3).end.at(MODE_CHANNEL - 1), 1000);
        EXPECT_EQ(steps.at(3).start.at(ROLL_CHANNEL - 1), 2000);
    }

    TEST_F(RcSequenceYaml, TheScalingOfRcGivesTheValuesBack)
    {
        ASSERT_EQ(parse("about: a\n"
                        "steps:\n"
                        "  - {name: a, ms: 1, roll: 0.52, pitch: -0.3337, yaw: -1, "
                        "throttle: 0.143, arm: true}\n"
                        "  - {name: b, ms: 1, roll: -0.001, pitch: 1, yaw: 0.777, throttle: 1, "
                        "arm: false}\n"),
                  SequenceResult::OK)
            << m_error;

        expectCommands(
            m_sequence.steps.at(0),
            {.roll = 0.52F, .pitch = -0.3337F, .yaw = -1.0F, .throttle = 0.143F, .armed = true});
        expectCommands(
            m_sequence.steps.at(1),
            {.roll = -0.001F, .pitch = 1.0F, .yaw = 0.777F, .throttle = 1.0F, .armed = false});
    }

    /** @brief A file refused: why, the line at fault and what the message names */
    struct Refusal
    {
        std::string text;
        SequenceResult result;
        int line;
        std::string_view named;
    };

    /** @brief A file whose second step, on line 4, has these entries */
    std::string withStep(const std::string &entries)
    {
        return "about: a\nsteps:\n  - {name: a, ms: 1}\n  - {" + entries + "}\n";
    }

    /** @brief A file whose second step, on line 4, is whole but for this entry */
    std::string withEntry(const std::string &entry)
    {
        return withStep("name: b, ms: 1, " + entry);
    }

    /** @brief Each way a file is refused */
    std::vector<Refusal> refusals()
    {
        using enum SequenceResult;
        return {
            {.text = followedBy("---\n  - {name: b, ms: 1}\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("---\n---\n  - x\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("---\n---\nfoo: 1\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("---\n~\n---\nfoo: 1\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("--- ~\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("---\n# - {name: b, ms: 1}\n---\n  - {name: c, ms: 1}\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = followedBy("---\n"),
             .result = NOT_YAML,
             .line = 4,
             .named = "second document"},
            {.text = "---\n---\nabout: a\n",
             .result = NOT_YAML,
             .line = 2,
             .named = "second document"},
            {.text = "about: a\nsteps: [1\n", .result = NOT_YAML, .line = 3, .named = "not YAML"},
            {.text = withEntry("rol: 0"), .result = BAD_KEY, .line = 4, .named = "'rol'"},
            {.text = "about: a\nspeed: 2\nsteps:\n  - {name: a, ms: 1}\n",
             .result = BAD_KEY,
             .line = 2,
             .named = "'speed'"},
            {.text = "about: a\nsteps:\n  - name: a\n    ms: 1\n    roll: 0\n    roll: 1\n",
             .result = BAD_KEY,
             .line = 6,
             .named = "'roll'"},
            {.text = "about: a\nsteps:\n  - {name: a, ms: 1}\nabout: b\n",
             .result = BAD_KEY,
             .line = 4,
             .named = "'about'"},
            {.text = withEntry("[1]: 0"), .result = BAD_KEY, .line = 4, .named = "key"},
            {.text = "# no text\nsteps:\n  - {name: a, ms: 1}\n",
             .result = MISSING,
             .line = 2,
             .named = "'about'"},
            {.text = "", .result = MISSING, .line = 1, .named = "'about'"},
            {.text = "\nabout: a\n", .result = MISSING, .line = 2, .named = "'steps'"},
            {.text = withStep("ms: 1"), .result = MISSING, .line = 4, .named = "'name'"},
            {.text = withStep("name: b"), .result = MISSING, .line = 4, .named = "'ms'"},
            {.text = withEntry("roll: 1.1"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = withEntry("pitch: -1.001"),
             .result = BAD_VALUE,
             .line = 4,
             .named = "'pitch'"},
            {.text = withEntry("yaw: inf"), .result = BAD_VALUE, .line = 4, .named = "'yaw'"},
            {.text = withEntry("throttle: -0.1"),
             .result = BAD_VALUE,
             .line = 4,
             .named = "'throttle'"},
            {.text = withEntry("roll: .nan"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = withEntry("roll: nan"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = withEntry("roll: '0,3'"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = "about: a\nsteps:\n  - name: a\n    ms: 1\n    roll: 0,3\n",
             .result = BAD_VALUE,
             .line = 5,
             .named = "'roll'"},
            {.text = withEntry("roll: [1]"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = withEntry("roll:"), .result = BAD_VALUE, .line = 4, .named = "'roll'"},
            {.text = withEntry("arm: yes"), .result = BAD_VALUE, .line = 4, .named = "'arm'"},
            {.text = withEntry("mode: rate"), .result = BAD_VALUE, .line = 4, .named = "'mode'"},
            {.text = withEntry("mode: true"), .result = BAD_VALUE, .line = 4, .named = "'mode'"},
            {.text = withEntry("mode: [acro]"), .result = BAD_VALUE, .line = 4, .named = "'mode'"},
            {.text = withEntry("ramp: 1"), .result = BAD_VALUE, .line = 4, .named = "'ramp'"},
            {.text = withStep("name: b, ms: 0"), .result = BAD_VALUE, .line = 4, .named = "'ms'"},
            {.text = withStep("name: b, ms: -5"), .result = BAD_VALUE, .line = 4, .named = "'ms'"},
            {.text = withStep("name: b, ms: 1.5"), .result = BAD_VALUE, .line = 4, .named = "'ms'"},
            {.text = withStep("name: b, ms: 4294967296"),
             .result = BAD_VALUE,
             .line = 4,
             .named = "'ms'"},
            {.text = withStep("name: [b], ms: 1"),
             .result = BAD_VALUE,
             .line = 4,
             .named = "'name'"},
            {.text = "about: [a]\nsteps:\n  - {name: a, ms: 1}\n",
             .result = BAD_VALUE,
             .line = 1,
             .named = "'about'"},
            {.text = "about: a\nexpect:\nsteps:\n  - {name: a, ms: 1}\n",
             .result = BAD_VALUE,
             .line = 2,
             .named = "'expect'"},
            {.text = "about: a\nsteps: 3\n", .result = BAD_VALUE, .line = 2, .named = "'steps'"},
            {.text = "about: a\nsteps:\n  - waits\n",
             .result = BAD_VALUE,
             .line = 3,
             .named = "step"},
            {.text = "\n- about\n", .result = BAD_VALUE, .line = 2, .named = "map"},
            {.text = "about: a\nsteps: []\n", .result = NO_STEP, .line = 2, .named = "'steps'"},
            {.text = "about: a\nsteps:\n", .result = NO_STEP, .line = 2, .named = "'steps'"},
        };
    }

    /** @brief Check that an error starts with the line at fault, and names what is */
    void expectError(const std::string &error, const Refusal &refusal)
    {
        EXPECT_TRUE(error.starts_with("line " + std::to_string(refusal.line) + ": ")) << error;
        EXPECT_NE(error.find(refusal.named), std::string::npos) << error;
    }

    /** @brief Check that a sequence was left as it was before a file refused */
    void expectOld(const RcSequence &sequence)
    {
        EXPECT_EQ(sequence.about, "old");
        EXPECT_EQ(sequence.expect, "old");
        ASSERT_EQ(sequence.steps.size(), 1U);
        EXPECT_EQ(sequence.steps.at(0).name, "old");
    }

    TEST_F(RcSequenceYaml, EachRefusalHasItsLineAndItsReason)
    {
        for (const Refusal &refusal : refusals())
        {
            SCOPED_TRACE(refusal.text);
            m_sequence = {.about = "old", .expect = "old", .steps = {{.name = "old"}}};
            m_error.clear();

            EXPECT_EQ(parse(refusal.text), refusal.result) << m_error;

            expectError(m_error, refusal);
            expectOld(m_sequence);
        }
    }

    /** @brief The sequences of the repository */
    std::vector<std::filesystem::path> sequenceFiles()
    {
        std::vector<std::filesystem::path> files;
        std::error_code error;
        for (const auto &entry :
             std::filesystem::directory_iterator{QUADRILLE_SEQUENCES_DIR, error})
        {
            if (entry.path().extension() == ".yaml")
            {
                files.push_back(entry.path());
            }
        }
        return files;
    }

    /** @brief The length of a whole script */
    act::os::Clock::duration lengthOf(const std::vector<RcScriptStep> &steps)
    {
        act::os::Clock::duration length{};
        for (const RcScriptStep &step : steps)
        {
            length += step.length;
        }
        return length;
    }

    TEST_F(RcSequenceYaml, TheSequencesOfTheRepositoryAreRead)
    {
        const std::vector<std::filesystem::path> files = sequenceFiles();
        ASSERT_FALSE(files.empty()) << "no .yaml in " << QUADRILLE_SEQUENCES_DIR;

        act::os::Clock::duration together{};
        for (const std::filesystem::path &path : files)
        {
            SCOPED_TRACE(path.string());
            std::ifstream file{path};
            ASSERT_TRUE(file.is_open());
            const std::string text{std::istreambuf_iterator<char>{file}, {}};

            ASSERT_EQ(parse(text), SequenceResult::OK) << m_error;

            EXPECT_FALSE(m_sequence.expect.empty());
            const act::os::Clock::duration length = lengthOf(m_sequence.steps);
            EXPECT_LT(length, 40s);
            together += length;
        }
        EXPECT_LT(together, 300s);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::rc
