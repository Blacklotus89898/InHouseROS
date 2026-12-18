#include "bag.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include <vector>

using ihrs::tools::BagReader;
using ihrs::tools::BagSample;
using ihrs::tools::BagTopic;
using ihrs::tools::BagWriter;

namespace {

/// A file name of its own, removed at the end.
struct TempFile {
    std::string path = (std::filesystem::temp_directory_path() /
                        ("ihrs_bag_test_" + std::to_string(::getpid()) + "_" +
                         ::testing::UnitTest::GetInstance()->current_test_info()->name()))
                           .string();
    ~TempFile() { std::remove(path.c_str()); }
};

std::vector<std::byte> bytes(std::initializer_list<int> values) {
    std::vector<std::byte> out;
    for (int v : values) {
        out.push_back(static_cast<std::byte>(v));
    }
    return out;
}

std::vector<BagReader::Entry> read_all(const std::string& path, bool* truncated = nullptr) {
    BagReader bag(path);
    std::vector<BagReader::Entry> out;
    BagReader::Entry e;
    while (bag.next(e)) {
        out.push_back(e);
    }
    if (truncated != nullptr) {
        *truncated = bag.truncated();
    }
    return out;
}

} // namespace

TEST(BagTest, ReadsBackTopicsAndSamplesInOrder) {
    const TempFile file;
    {
        BagWriter bag(file.path);
        EXPECT_EQ(bag.add_topic(3, 16, "/robot_odom", "/odom", "Odom"), 0);
        EXPECT_EQ(bag.add_topic(1, 2, "/seg", "", ""), 1);
        bag.add_sample(0, 10, bytes({1, 2, 3}));
        bag.add_sample(1, 20, bytes({9}));
        bag.add_sample(0, 30, bytes({4, 5, 6}));
    }
    bool truncated = true;
    const auto entries = read_all(file.path, &truncated);
    EXPECT_FALSE(truncated);
    ASSERT_EQ(entries.size(), 5U);
    const auto& odom = std::get<BagTopic>(entries[0]);
    EXPECT_EQ(odom.id, 0);
    EXPECT_EQ(odom.element_size, 3U);
    EXPECT_EQ(odom.depth, 16U);
    EXPECT_EQ(odom.segment, "/robot_odom");
    EXPECT_EQ(odom.topic, "/odom");
    EXPECT_EQ(odom.type, "Odom");
    EXPECT_EQ(std::get<BagTopic>(entries[1]).topic, "");
    const auto& last = std::get<BagSample>(entries[4]);
    EXPECT_EQ(last.id, 0);
    EXPECT_EQ(last.time_ns, 30);
    EXPECT_EQ(last.data, bytes({4, 5, 6}));
    EXPECT_EQ(std::get<BagSample>(entries[3]).data, bytes({9}));
}

TEST(BagTest, ARecordingCutShortEndsAtItsLastWholeRecord) {
    const TempFile file;
    {
        BagWriter bag(file.path);
        bag.add_topic(4, 2, "/s", "/t", "T");
        bag.add_sample(0, 1, bytes({1, 2, 3, 4}));
        bag.add_sample(0, 2, bytes({5, 6, 7, 8}));
    }
    // Cut the last sample in half, as a killed recorder may leave it.
    std::filesystem::resize_file(file.path, std::filesystem::file_size(file.path) - 2);
    bool truncated = false;
    const auto entries = read_all(file.path, &truncated);
    EXPECT_TRUE(truncated);
    ASSERT_EQ(entries.size(), 2U);
    EXPECT_EQ(std::get<BagSample>(entries[1]).time_ns, 1);
}

TEST(BagTest, RefusesWrongSizesAndOtherFiles) {
    const TempFile file;
    BagWriter bag(file.path);
    bag.add_topic(2, 2, "/s", "/t", "T");
    EXPECT_THROW(bag.add_sample(0, 1, bytes({1})), std::invalid_argument);
    EXPECT_THROW(bag.add_sample(1, 1, bytes({1, 2})), std::invalid_argument);

    const TempFile other;
    std::ofstream(other.path) << "not a recording";
    EXPECT_THROW(BagReader{other.path}, std::runtime_error);
    EXPECT_THROW(BagReader{other.path + "_missing"}, std::runtime_error);
}

TEST(BagTest, RefusesAMalformedRecord) {
    const TempFile file;
    {
        std::ofstream out(file.path, std::ios::binary);
        out.write(ihrs::tools::kBagMagic, sizeof ihrs::tools::kBagMagic);
        const char kind = 2; // a sample of a topic that was never described
        const std::uint32_t length = 11;
        out.put(kind);
        out.write(reinterpret_cast<const char*>(&length), sizeof length);
        out.write("\0\0\0\0\0\0\0\0\0\0\0", length);
    }
    EXPECT_THROW(read_all(file.path), std::runtime_error);
}
