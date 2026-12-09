#include "datalink/models/service_claim.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/service_list.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <format>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using SysTime = time::TimePoint<time::SystemClock>;
    using LinkResult = ServiceList::LinkResult;

    constexpr NodeId NODE = 0xD1;
    constexpr std::uint32_t TAKEN_ID = 4;
    constexpr std::uint32_t OTHER_ID = 5;
    const SysTime NOW{std::chrono::seconds(1)};

    /** @brief A service that writes each call down in a log shared with the others */
    class LoggingService final : public AbsDatalinkService
    {
      public:
        LoggingService(std::string name, std::vector<std::string> &log, std::uint32_t takenId)
            : m_name(std::move(name)),
              m_log(log),
              m_takenId(takenId)
        {
        }

        [[nodiscard]] bool onMessage(NodeId /*source*/,
                                     std::uint32_t messageId,
                                     std::span<const std::uint8_t> /*payload*/,
                                     SysTime /*now*/) override
        {
            m_log.push_back(std::format("{} message {}", m_name, messageId));
            return messageId == m_takenId;
        }

        void onNodeAppeared(NodeId node, NodeType /*type*/) override
        {
            m_log.push_back(std::format("{} appeared {:x}", m_name, node));
        }

        void onNodeLost(NodeId node, NodeType /*type*/) override
        {
            m_log.push_back(std::format("{} lost {:x}", m_name, node));
        }

        void onNodeForgotten(NodeId node) override
        {
            m_log.push_back(std::format("{} forgotten {:x}", m_name, node));
        }

        void process(SysTime /*now*/) override
        {
            m_log.push_back(std::format("{} process", m_name));
        }

      private:
        std::string m_name;
        std::vector<std::string> &m_log;
        std::uint32_t m_takenId;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ServiceListTest : public ::testing::Test
    {
      protected:
        std::vector<std::string> m_log;
        LoggingService m_a{"a", m_log, OTHER_ID};
        LoggingService m_b{"b", m_log, TAKEN_ID};
        LoggingService m_c{"c", m_log, TAKEN_ID};
        ServiceLink m_linkA{.service = &m_a,
                            .claim = {.kind = ServiceKind::RELIABLE_SENDER, .messageId = OTHER_ID}};
        ServiceLink m_linkB{.service = &m_b,
                            .claim = {.kind = ServiceKind::RELIABLE_SENDER, .messageId = TAKEN_ID}};
        ServiceLink m_linkC{
            .service = &m_c,
            .claim = {.kind = ServiceKind::RELIABLE_RECEIVER, .messageId = TAKEN_ID}};
        ServiceList m_list;
    };

    TEST_F(ServiceListTest, AMessageIsOfferedInTheOrderOfLinkingUntilOneTakesIt)
    {
        ASSERT_EQ(m_list.link(m_linkA), LinkResult::OK);
        ASSERT_EQ(m_list.link(m_linkB), LinkResult::OK);
        ASSERT_EQ(m_list.link(m_linkC), LinkResult::OK);

        EXPECT_TRUE(m_list.offer(NODE, TAKEN_ID, {}, NOW));
        EXPECT_EQ(m_log, (std::vector<std::string>{"a message 4", "b message 4"}));

        m_log.clear();
        EXPECT_FALSE(m_list.offer(NODE, OTHER_ID + 1, {}, NOW));
        EXPECT_EQ(m_log, (std::vector<std::string>{"a message 6", "b message 6", "c message 6"}));
    }

    TEST_F(ServiceListTest, EveryServiceIsToldInTheOrderOfLinking)
    {
        ASSERT_EQ(m_list.link(m_linkB), LinkResult::OK);
        ASSERT_EQ(m_list.link(m_linkA), LinkResult::OK);

        m_list.tellAppeared(NODE, NodeType::BACKEND);
        m_list.tellLost(NODE, NodeType::BACKEND);
        m_list.tellForgotten(NODE);
        m_list.process(NOW);

        EXPECT_EQ(m_log,
                  (std::vector<std::string>{"b appeared d1",
                                            "a appeared d1",
                                            "b lost d1",
                                            "a lost d1",
                                            "b forgotten d1",
                                            "a forgotten d1",
                                            "b process",
                                            "a process"}));
    }

    TEST_F(ServiceListTest, ASecondLinkOfTheSameClaimIsRefused)
    {
        LoggingService twin{"twin", m_log, TAKEN_ID};
        ServiceLink twinLink{.service = &twin, .claim = m_linkB.claim};

        ASSERT_EQ(m_list.link(m_linkB), LinkResult::OK);
        EXPECT_EQ(m_list.link(twinLink), LinkResult::CLAIMED);
        EXPECT_EQ(m_list.link(m_linkB), LinkResult::CLAIMED);
        m_list.process(NOW);

        EXPECT_EQ(m_log, (std::vector<std::string>{"b process"}));
    }

    TEST_F(ServiceListTest, AServiceUnlinkedIsCalledNoMoreAndMayBeLinkedAgain)
    {
        ASSERT_EQ(m_list.link(m_linkA), LinkResult::OK);
        ASSERT_EQ(m_list.link(m_linkB), LinkResult::OK);
        ASSERT_EQ(m_list.link(m_linkC), LinkResult::OK);

        m_list.unlink(m_linkB);
        m_list.unlink(m_linkB);
        m_list.process(NOW);
        EXPECT_EQ(m_log, (std::vector<std::string>{"a process", "c process"}));

        m_log.clear();
        ASSERT_EQ(m_list.link(m_linkB), LinkResult::OK);
        m_list.process(NOW);
        EXPECT_EQ(m_log, (std::vector<std::string>{"a process", "c process", "b process"}));
    }

} // namespace
} // namespace quadrille::datalink
