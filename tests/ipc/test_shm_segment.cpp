// What every shared-memory endpoint relies on: how segments are created,
// attached to, protected and removed. Tested through the ring where possible.
#include <ihrs/ipc/detail/shm_segment.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <type_traits>
#include <unistd.h>

using namespace ihrs::ipc;
using namespace std::chrono_literals;

namespace {

/// Creates a raw segment the way a crashed/slow creator would leave it.
class RawSegment {
public:
    RawSegment(const std::string& name, off_t size, mode_t mode = 0600) : name_(name) {
        fd_ = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, mode);
        if (fd_ != -1) {
            (void)::fchmod(fd_, mode); // exact mode, independent of the umask
        }
        if (fd_ != -1 && size > 0 && ::ftruncate(fd_, size) != 0) { // zero-filled
            ::close(fd_);
            ::shm_unlink(name_.c_str());
            fd_ = -1;
        }
    }
    ~RawSegment() {
        if (fd_ != -1) {
            ::close(fd_);
            ::shm_unlink(name_.c_str());
        }
    }
    RawSegment(const RawSegment&) = delete;
    RawSegment& operator=(const RawSegment&) = delete;
    [[nodiscard]] bool ok() const { return fd_ != -1; }

private:
    std::string name_;
    int fd_ = -1;
};

std::string unique_name(const std::string& tag) {
    return "/ihrs_segment_" + tag + "_" + std::to_string(::getpid());
}

} // namespace

static_assert(!std::is_copy_constructible_v<ShmRingPublisher<int>>,
              "SHM endpoints own a mapping: copying would double-unmap");
static_assert(!std::is_copy_constructible_v<ShmRingSubscriber<int>>,
              "SHM endpoints own a mapping: copying would double-unmap");

// Regression: a subscriber attaching to a segment whose creator never
// finished initializing used to spin forever.
TEST(ShmSegmentTest, AttachToUninitializedSegmentTimesOut) {
    const auto name = unique_name("uninit");
    RawSegment raw(name, 4096);
    ASSERT_TRUE(raw.ok());

    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_THROW(ShmRingSubscriber<int>(name, 100ms), std::runtime_error);
    EXPECT_LT(std::chrono::steady_clock::now() - t0, 2s);
}

// Regression: attaching between the creator's shm_open() and ftruncate()
// mapped a zero-length file, and the first access raised SIGBUS.
TEST(ShmSegmentTest, AttachBeforeCreatorSizedSegmentThrows) {
    const auto name = unique_name("unsized");
    RawSegment raw(name, 0);
    ASSERT_TRUE(raw.ok());
    EXPECT_THROW(ShmRingSubscriber<int>(name, 100ms), std::runtime_error);
}

// Regression: the name was stored as a borrowed const char*, so passing a
// temporary string made shm_unlink() read freed memory at destruction.
TEST(ShmSegmentTest, CreatorOwnsNameAndUnlinksOnDestruction) {
    const auto name = unique_name("owned");
    { ShmRingPublisher<int> pub(std::string(name), 4); }
    errno = 0;
    EXPECT_EQ(::shm_open(name.c_str(), O_RDWR, 0), -1);
    EXPECT_EQ(errno, ENOENT);
}

// Segments are private to the creating user: other local users must not be
// able to read samples or tamper with the header.
TEST(ShmSegmentTest, IsCreatedOwnerOnly) {
    const auto name = unique_name("perm");
    ShmRingPublisher<int> pub(name, 4);

    const int fd = ::shm_open(name.c_str(), O_RDONLY, 0);
    ASSERT_NE(fd, -1);
    struct stat st {};
    ASSERT_EQ(::fstat(fd, &st), 0);
    ::close(fd);
    EXPECT_EQ(st.st_mode & 0777, 0600u);
    EXPECT_EQ(st.st_uid, ::geteuid());
}

// Regression: a segment with group/other access (e.g. left by an older
// build that created 0666 segments) may already be mapped by another user,
// so the owner check alone is not enough: refuse it.
TEST(ShmSegmentTest, RefusesSegmentAccessibleByOthers) {
    using detail::ShmSegment;
    const auto tight = unique_name("tight");
    RawSegment ok(tight, 4096, 0600);
    ASSERT_TRUE(ok.ok());
    EXPECT_NO_THROW(ShmSegment(tight, 4096, ShmSegment::Mode::AttachReadOnly, 100ms));

    const auto loose = unique_name("loose");
    RawSegment raw(loose, 4096, 0666);
    ASSERT_TRUE(raw.ok());
    EXPECT_THROW(ShmSegment(loose, 4096, ShmSegment::Mode::AttachReadOnly, 100ms),
                 std::runtime_error);
    EXPECT_THROW(ShmRingPublisher<int>(loose, 4), std::runtime_error);
}

// A caller that waits for a publisher must be able to tell "not there yet"
// from errors that waiting does not solve.
TEST(ShmSegmentTest, MissingPublisherHasItsOwnError) {
    EXPECT_THROW(ShmRingSubscriber<int>(unique_name("missing"), 0ms), NoPublisherError);

    const auto unsized = unique_name("nosize");
    RawSegment empty(unsized, 0);
    ASSERT_TRUE(empty.ok());
    EXPECT_THROW(ShmRingSubscriber<int>(unsized, 0ms), NoPublisherError);

    ShmRingPublisher<int> other(unique_name("type"), 4);
    try {
        ShmRingSubscriber<double> sub(other.name(), 0ms);
        FAIL() << "accepted a ring of another type";
    } catch (const NoPublisherError&) {
        FAIL() << "the publisher is there";
    } catch (const std::runtime_error&) {
        // as it should be
    }
}
