#include <ihrs/version.hpp>

#include <gtest/gtest.h>

#include <string>

// IHRS_EXPECTED_VERSION is the project version CMake built with.
TEST(Version, MatchesProject) {
    const std::string parts = std::to_string(IHRS_VERSION_MAJOR) + "." +
                              std::to_string(IHRS_VERSION_MINOR) + "." +
                              std::to_string(IHRS_VERSION_PATCH);
    EXPECT_EQ(parts, IHRS_EXPECTED_VERSION);
    EXPECT_EQ(std::string(IHRS_VERSION_STRING), IHRS_EXPECTED_VERSION);
}
