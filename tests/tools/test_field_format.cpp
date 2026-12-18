#include "field_format.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Imu {
    double ax, ay;
    std::int32_t seq;
    std::uint8_t flags;
    float temperature;
    char name[6];
};

template <typename T>
std::vector<std::byte> bytes_of(const T& value) {
    std::vector<std::byte> out(sizeof(T));
    std::memcpy(out.data(), &value, sizeof(T));
    return out;
}

} // namespace

TEST(FieldFormatTest, DecodesFieldsWithTheirNaturalAlignment) {
    const FieldFormat format("f64,f64,i32,u8,f32,str6");
    const Imu imu{1.5, -2.0, -7, 200, 36.5F, "gyro"};
    EXPECT_EQ(format.size(), sizeof(Imu));
    EXPECT_EQ(format.print(bytes_of(imu)), "1.5 -2 -7 200 36.5 \"gyro\"");
}

TEST(FieldFormatTest, CanRoundFloatingPointNumbers) {
    const FieldFormat format("f64x3,f32,i32");
    struct S {
        double a, b, c;
        float d;
        std::int32_t e;
    };
    EXPECT_EQ(format.print(bytes_of(S{2.0 / 3.0, 1.0100000000000005, -1e-9, 0.1F, 1234567}), 5),
              "0.66667 1.01 -1e-09 0.1 1234567");
}

TEST(FieldFormatTest, RepeatsAField) {
    const FieldFormat format("f32x3,u64");
    struct S {
        float v[3];
        std::uint64_t n;
    };
    EXPECT_EQ(format.size(), sizeof(S));
    EXPECT_EQ(format.print(bytes_of(S{{1, 2, 3}, 9})), "1 2 3 9");
}

TEST(FieldFormatTest, StringWithoutTerminatorStaysInItsField) {
    const FieldFormat format("str3,u8");
    const std::vector<std::byte> data{std::byte{'a'}, std::byte{'b'}, std::byte{'c'}, std::byte{4}};
    EXPECT_EQ(format.print(data), "\"abc\" 4");
}

TEST(FieldFormatTest, ControlCharactersCannotReachTheTerminal) {
    const FieldFormat format("str4");
    const std::vector<std::byte> data{std::byte{0x1b}, std::byte{'['}, std::byte{'m'}, std::byte{0}};
    EXPECT_EQ(format.print(data), "\".[m\"");
}

TEST(FieldFormatTest, RejectsBadFormats) {
    for (const char* bad : {"", "f64,", "f16", "str", "str0", "f64x0", "f64x", "i32x-1", "f64 f64",
                            "str99999999999999999999", "f64x9999999"}) {
        EXPECT_THROW(FieldFormat{bad}, std::invalid_argument) << bad;
    }
}

TEST(FieldFormatTest, RefusesASampleOfAnotherSize) {
    const FieldFormat format("f64");
    EXPECT_THROW((void)format.print(std::vector<std::byte>(4)), std::invalid_argument);
}

TEST(HexDumpTest, ShowsOffsetsBytesAndText) {
    std::vector<std::byte> data;
    for (const char c : std::string("InHouseROS ring\n!")) {
        data.push_back(static_cast<std::byte>(c));
    }
    EXPECT_EQ(hex_dump(data),
              "0000  49 6e 48 6f 75 73 65 52 4f 53 20 72 69 6e 67 0a  |InHouseROS ring.|\n"
              "0010  21                                               |!|\n");
}

TEST(FieldFormatTest, ParsesValuesIntoTheLayoutItPrints) {
    const FieldFormat format("f64x2,i32,u8,f32,str6");
    EXPECT_EQ(format.value_count(), 6U);
    const std::vector<std::byte> sample =
        format.parse({"1.5", "-2e3", "-7", "255", "+0.25", "front"});
    ASSERT_EQ(sample.size(), sizeof(Imu));
    Imu imu{};
    std::memcpy(&imu, sample.data(), sizeof(Imu));
    EXPECT_EQ(imu.ax, 1.5);
    EXPECT_EQ(imu.ay, -2000.0);
    EXPECT_EQ(imu.seq, -7);
    EXPECT_EQ(imu.flags, 255);
    EXPECT_EQ(imu.temperature, 0.25F);
    EXPECT_STREQ(imu.name, "front");
    EXPECT_EQ(format.print(sample), "1.5 -2000 -7 255 0.25 \"front\"");
}

TEST(FieldFormatTest, RefusesValuesThatDoNotFit) {
    const FieldFormat format("u8,i16,str3");
    EXPECT_NO_THROW((void)format.parse({"0", "-32768", "ab"}));
    for (const std::vector<std::string>& values : std::vector<std::vector<std::string>>{
             {"0", "0"},             // too few
             {"0", "0", "a", "b"},   // too many
             {"256", "0", "a"},      // out of range
             {"-1", "0", "a"},       // unsigned
             {"1.5", "0", "a"},      // not whole
             {"0", "", "a"},         // empty
             {"0", "+-1", "a"},      // two signs
             {"0", "0x10", "a"},     // hex
             {"0", "0", "abc"},      // no room for the terminator
         }) {
        EXPECT_THROW((void)format.parse(values), std::invalid_argument) << values[0];
    }
}
