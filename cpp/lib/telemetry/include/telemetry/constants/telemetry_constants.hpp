#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "telemetry.pb.h"

#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

/** @name The ids of the messages */
///@{
constexpr std::uint32_t CONFIG_ID = 17;      ///< telemetry.Config
constexpr std::uint32_t DESCRIPTION_ID = 18; ///< telemetry.Description
///@}

/** @brief The most groups a drone has: the group of a sample is on five bits, and the groups of a
 * row on the ground are a mask of 32 */
constexpr std::size_t MAX_GROUPS = 32;

/** @brief The most channels a group has: a choice; a sample of as many fits a block alone */
constexpr std::size_t MAX_CHANNELS = 75;

/** @brief The channels of a group in one part of its description: a part fits one record */
constexpr std::size_t CHANNELS_PER_PART = 3;

/** @brief The size of the name of a channel, in characters: a choice */
constexpr std::size_t NAME_SIZE = 16;

/** @brief The size of the unit of a channel, in characters: a choice */
constexpr std::size_t UNIT_SIZE = 8;

/** @brief The size of the path of a group, in characters, a choice: `root`, or names of
 *         [a-z0-9_-] joined by dots */
constexpr std::size_t PATH_SIZE = 32;

/** @brief The most entries a configuration has */
constexpr std::size_t MAX_CONFIG_ENTRIES = 32;

/** @brief The entries of a configuration in one message */
constexpr std::size_t CONFIG_ENTRIES_PER_PART = 4;

/** @brief The most bytes a block of samples has: the payload of a bulk block of datalink */
constexpr std::size_t SAMPLE_BLOCK_SIZE = datalink::BULK_PAYLOAD_SIZE;

/** @brief The first byte of a block of samples: one more each time its format changes */
constexpr std::uint8_t SAMPLE_BLOCK_FORMAT = 1;

/** @brief The bit of the first byte of a sample that tells that its time follows */
constexpr std::uint8_t SAMPLE_TIME_FOLLOWS = 0x20;

/** @brief The most bytes a block has before its samples: the format, the start, the configuration
 *         and the samples lost on 32 bits, and a time on 64 */
constexpr std::size_t MAX_SAMPLE_BLOCK_HEADER = 1 + sizeof(std::uint32_t) + 5 + 5 + 10;

/** @brief The bytes of the count of a channel */
constexpr std::size_t CHANNEL_COUNT_SIZE = sizeof(std::int16_t);

static_assert(MAX_GROUPS <= SAMPLE_TIME_FOLLOWS, "the group of a sample must fit below the bit");
static_assert(MAX_SAMPLE_BLOCK_HEADER + 1 + (CHANNEL_COUNT_SIZE * MAX_CHANNELS) <=
                  SAMPLE_BLOCK_SIZE,
              "a sample of MAX_CHANNELS channels must fit a block alone");

/** @brief The highest rate of a group, in Hz */
constexpr std::uint32_t MAX_RATE_HZ = 65'535;

// The sizes above are those of telemetry.options, and the ids those of the generated messages.
static_assert(sizeof(telemetry_Description::channels) / sizeof(telemetry_Channel) ==
                  CHANNELS_PER_PART,
              "telemetry.options: Description.channels max_count must be CHANNELS_PER_PART");
static_assert(sizeof(telemetry_Channel::name) == NAME_SIZE + 1,
              "telemetry.options: Channel.name max_size must be NAME_SIZE + 1");
static_assert(sizeof(telemetry_Channel::unit) == UNIT_SIZE + 1,
              "telemetry.options: Channel.unit max_size must be UNIT_SIZE + 1");
static_assert(sizeof(telemetry_Description::path) == PATH_SIZE + 1,
              "telemetry.options: Description.path max_size must be PATH_SIZE + 1");
static_assert(sizeof(telemetry_ConfigEntry::path) == PATH_SIZE + 1,
              "telemetry.options: ConfigEntry.path max_size must be PATH_SIZE + 1");
static_assert(sizeof(telemetry_Config::entries) / sizeof(telemetry_ConfigEntry) ==
                  CONFIG_ENTRIES_PER_PART,
              "telemetry.options: Config.entries max_count must be CONFIG_ENTRIES_PER_PART");
static_assert(nanopb::MessageDescriptor<telemetry_Config>::msgid() == CONFIG_ID,
              "telemetry.options: Config msgid must be CONFIG_ID");
static_assert(nanopb::MessageDescriptor<telemetry_Description>::msgid() == DESCRIPTION_ID,
              "telemetry.options: Description msgid must be DESCRIPTION_ID");

// Each message fits the payload of a record of the reliable delivery.
static_assert(telemetry_Config_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a Config must fit the payload of a reliable record");
static_assert(telemetry_Description_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a Description must fit the payload of a reliable record");

} // namespace quadrille::telemetry
