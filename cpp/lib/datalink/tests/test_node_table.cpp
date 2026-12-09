#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/route.hpp"
#include "datalink/services/node_table.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""ms;
    using Kind = NodeTable::AnnounceOutcome::Kind;
    using Now = time::TimePoint<time::SystemClock>;

    constexpr NodeId NODE_A = 1;
    constexpr NodeId NODE_B = 2;
    constexpr NodeId NODE_C = 3;
    constexpr NodeId NODE_D = 4;
    constexpr std::uint32_t START = 10;
    constexpr Route ROUTE_1{.link = 0, .neighbour = 100};
    constexpr Route ROUTE_2{.link = 1, .neighbour = 200};
    constexpr Route ROUTE_3{.link = 0, .neighbour = 300};

    const Now T0{std::chrono::seconds(5)};

    Now at(std::chrono::milliseconds offset)
    {
        return T0 + offset;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class NodeTableTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            std::ranges::fill(m_entries, NodeEntry{});
        }

        std::array<NodeEntry, 3> m_entries{};
        NodeTable m_table{m_entries};
    };

    TEST_F(NodeTableTest, ANewNodeAppearsOnItsAnnouncement)
    {
        const auto outcome =
            m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);

        EXPECT_EQ(outcome.kind, Kind::APPEARED);
        EXPECT_FALSE(outcome.forgotten.has_value());
        const NodeEntry *entry = m_table.find(NODE_A);
        ASSERT_NE(entry, nullptr);
        EXPECT_EQ(entry->start, START);
        EXPECT_EQ(entry->type, NodeType::GATEWAY);
        EXPECT_EQ(entry->route, ROUTE_1);
        EXPECT_FALSE(entry->lost);
    }

    TEST_F(NodeTableTest, ASecondAnnouncementIsKnownAndRefreshesTheNode)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        const auto offset = std::chrono::seconds(7);

        const auto outcome =
            m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, offset, ROUTE_2, at(250ms));

        EXPECT_EQ(outcome.kind, Kind::KNOWN);
        const NodeEntry *entry = m_table.find(NODE_A);
        ASSERT_NE(entry, nullptr);
        EXPECT_EQ(entry->route, ROUTE_2);
        EXPECT_EQ(entry->displayOffset, std::optional<time::Duration>{offset});
        EXPECT_EQ(entry->lastHeard, at(250ms));
    }

    TEST_F(NodeTableTest, ANodeIsLostAfterLostAfterWithNothingHeard)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        std::vector<NodeId> lost;
        const auto onLost = [&lost](const NodeEntry &entry) { lost.push_back(entry.id); };

        m_table.collectLost(at(999ms), onLost);
        EXPECT_TRUE(lost.empty());

        m_table.collectLost(T0 + LOST_AFTER, onLost);
        ASSERT_EQ(lost.size(), 1U);
        EXPECT_EQ(lost[0], NODE_A);
        EXPECT_TRUE(m_table.find(NODE_A)->lost);

        m_table.collectLost(at(std::chrono::seconds(2)), onLost);
        EXPECT_EQ(lost.size(), 1U);
    }

    TEST_F(NodeTableTest, ALostNodeAppearsAgainOnItsAnnouncement)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        m_table.collectLost(at(std::chrono::seconds(2)), [](const NodeEntry &) {});

        const auto outcome = m_table.onAnnouncement(NODE_A,
                                                    START,
                                                    NodeType::GATEWAY,
                                                    std::nullopt,
                                                    ROUTE_1,
                                                    at(std::chrono::seconds(3)));

        EXPECT_EQ(outcome.kind, Kind::APPEARED);
        EXPECT_TRUE(outcome.wasLost);
        EXPECT_FALSE(m_table.find(NODE_A)->lost);
    }

    TEST_F(NodeTableTest, AnotherStartNumberIsARestart)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);

        const auto outcome = m_table.onAnnouncement(NODE_A,
                                                    START + 1,
                                                    NodeType::GATEWAY,
                                                    std::nullopt,
                                                    ROUTE_1,
                                                    at(250ms));

        EXPECT_EQ(outcome.kind, Kind::RESTARTED);
        EXPECT_FALSE(outcome.wasLost);
        EXPECT_EQ(m_table.find(NODE_A)->start, START + 1);
    }

    TEST_F(NodeTableTest, ALostNodeThatRestartsIsARestartThatWasLost)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        m_table.collectLost(at(2000ms), [](const NodeEntry &) {});

        const auto outcome = m_table.onAnnouncement(NODE_A,
                                                    START + 1,
                                                    NodeType::GATEWAY,
                                                    std::nullopt,
                                                    ROUTE_1,
                                                    at(3000ms));

        EXPECT_EQ(outcome.kind, Kind::RESTARTED);
        EXPECT_TRUE(outcome.wasLost);
        EXPECT_FALSE(m_table.find(NODE_A)->lost);
    }

    TEST_F(NodeTableTest, DataFromAnUnknownOrLostNodeIsNotHeard)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table
            .onAnnouncement(NODE_B, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, at(900ms));
        m_table.collectLost(at(1000ms), [](const NodeEntry &) {});

        EXPECT_FALSE(m_table.onHeard(NODE_C, ROUTE_1, at(1000ms)));
        EXPECT_FALSE(m_table.onHeard(NODE_A, ROUTE_1, at(1000ms)));
        EXPECT_TRUE(m_table.onHeard(NODE_B, ROUTE_2, at(1000ms)));
        EXPECT_EQ(m_table.find(NODE_B)->route, ROUTE_2);
        EXPECT_EQ(m_table.find(NODE_B)->lastHeard, at(1000ms));
    }

    TEST_F(NodeTableTest, LoseRoutedViaLosesTheNodesOfThatRouteOnly)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table.onAnnouncement(NODE_B, START, NodeType::BACKEND, std::nullopt, ROUTE_1, T0);
        (void)m_table.onAnnouncement(NODE_C, START, NodeType::GATEWAY, std::nullopt, ROUTE_2, T0);
        std::vector<NodeId> lost;
        const auto onLost = [&lost](const NodeEntry &entry) { lost.push_back(entry.id); };

        m_table.loseRoutedVia(ROUTE_3, onLost);
        EXPECT_TRUE(lost.empty());

        m_table.loseRoutedVia(ROUTE_1, onLost);
        EXPECT_EQ(lost, (std::vector<NodeId>{NODE_A, NODE_B}));
        EXPECT_TRUE(m_table.find(NODE_A)->lost);
        EXPECT_TRUE(m_table.find(NODE_B)->lost);
        EXPECT_FALSE(m_table.find(NODE_C)->lost);

        m_table.loseRoutedVia(ROUTE_1, onLost);
        EXPECT_EQ(lost.size(), 2U);
    }

    TEST_F(NodeTableTest, AFullTableForgetsTheLostNodeHeardTheLongestAgo)
    {
        (void)m_table
            .onAnnouncement(NODE_B, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, at(100ms));
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table
            .onAnnouncement(NODE_C, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, at(1500ms));
        // NODE_A (t0) and NODE_B (t0 + 100 ms) are lost, NODE_C is not
        m_table.collectLost(at(1200ms), [](const NodeEntry &) {});

        const auto outcome = m_table.onAnnouncement(NODE_D,
                                                    START,
                                                    NodeType::BACKEND,
                                                    std::nullopt,
                                                    ROUTE_2,
                                                    at(1600ms));

        EXPECT_EQ(outcome.kind, Kind::APPEARED);
        EXPECT_EQ(outcome.forgotten, std::optional<NodeId>{NODE_A});
        EXPECT_EQ(m_table.find(NODE_A), nullptr);
        EXPECT_NE(m_table.find(NODE_B), nullptr);
        EXPECT_NE(m_table.find(NODE_D), nullptr);
    }

    TEST_F(NodeTableTest, AFullTableWithNoLostNodeIgnoresTheNewNode)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table.onAnnouncement(NODE_B, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table.onAnnouncement(NODE_C, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);

        const auto outcome = m_table.onAnnouncement(NODE_D,
                                                    START,
                                                    NodeType::GATEWAY,
                                                    std::nullopt,
                                                    ROUTE_1,
                                                    at(10ms));

        EXPECT_EQ(outcome.kind, Kind::IGNORED_FULL);
        EXPECT_FALSE(outcome.forgotten.has_value());
        EXPECT_EQ(m_table.find(NODE_D), nullptr);
        EXPECT_NE(m_table.find(NODE_A), nullptr);
    }

    TEST_F(NodeTableTest, ForEachHeardSkipsLostNodesAndOtherTypes)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table
            .onAnnouncement(NODE_B, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, at(900ms));
        (void)m_table
            .onAnnouncement(NODE_C, START, NodeType::BACKEND, std::nullopt, ROUTE_1, at(900ms));
        m_table.collectLost(at(1000ms), [](const NodeEntry &) {});

        std::vector<NodeId> heard;
        m_table.forEachHeard(NodeType::GATEWAY,
                             [&heard](const NodeEntry &entry) { heard.push_back(entry.id); });

        ASSERT_EQ(heard.size(), 1U);
        EXPECT_EQ(heard[0], NODE_B);
    }

    TEST_F(NodeTableTest, ForEachOfVisitsTheLostNodesAndSkipsOtherTypes)
    {
        (void)m_table.onAnnouncement(NODE_A, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, T0);
        (void)m_table
            .onAnnouncement(NODE_B, START, NodeType::GATEWAY, std::nullopt, ROUTE_1, at(900ms));
        (void)m_table
            .onAnnouncement(NODE_C, START, NodeType::BACKEND, std::nullopt, ROUTE_1, at(900ms));
        m_table.collectLost(at(1000ms), [](const NodeEntry &) {});

        std::vector<NodeId> nodes;
        std::vector<bool> lost;
        m_table.forEachOf(NodeType::GATEWAY, [&nodes, &lost](const NodeEntry &entry) {
            nodes.push_back(entry.id);
            lost.push_back(entry.lost);
        });

        EXPECT_EQ(nodes, (std::vector<NodeId>{NODE_A, NODE_B}));
        EXPECT_EQ(lost, (std::vector<bool>{true, false}));
    }

} // namespace
} // namespace quadrille::datalink
