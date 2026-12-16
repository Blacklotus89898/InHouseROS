#include <ihrs/ipc/generic_shm_publisher.hpp>
#include <ihrs/ipc/generic_shm_subscriber.hpp>
#include <ihrs/ipc/detail/shm_segment.hpp>

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <type_traits>
#include <cerrno>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

using namespace ihrs::ipc;

namespace {

struct Payload {
  int counter{0};
  double value{0.0};
};

} // namespace

// Full shared-memory round trip: one publisher, one subscriber, both backed
// by the real POSIX shm implementation. Each run uses a unique segment name
// so the test never collides with leftovers or parallel runs.
TEST(GenericShmTest, PublisherSubscriberRoundTrip) {
  const std::string shm_name = "/ihrs_test_" + std::to_string(::getpid());

  std::atomic<int> last_counter{-1};
  std::atomic<bool> in_order{true};

  GenericSHMPublisher<Payload> pub(
      shm_name.c_str(), sizeof(Payload) + 256,
      [](int count) {
        return Payload{count, count * 1.5};
      },
      200); // Hz: fast enough that the test finishes quickly

  GenericSHMSubscriber<Payload> sub(
      shm_name.c_str(), sizeof(Payload) + 256,
      [&](const Payload& p) {
        if (p.counter < last_counter.load()) {
          in_order = false;
        }
        last_counter.store(p.counter);
      },
      200);

  std::thread pub_thread([&] { pub.run(); });
  std::thread sub_thread([&] { sub.run(); });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (last_counter.load() < 4 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  pub.stop();
  sub.stop();
  pub_thread.join();
  sub_thread.join();

  // Polling may read a sample twice or skip one, but never goes back.
  EXPECT_GE(last_counter.load(), 4);
  EXPECT_TRUE(in_order.load());
}

TEST(GenericShmTest, StopReturnsPromptly) {
  const std::string shm_name = "/ihrs_test_stop_" + std::to_string(::getpid());

  GenericSHMPublisher<Payload> pub(
      shm_name.c_str(), sizeof(Payload) + 256, [](int) { return Payload{}; }, 10);

  std::thread pub_thread([&] { pub.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const auto t0 = std::chrono::steady_clock::now();
  pub.stop();
  pub_thread.join();
  const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0);

  EXPECT_LT(elapsed.count(), 2.0);
}

// Validates the platform behavior our robust-mutex recovery relies on:
// a lock owner that dies while holding a PTHREAD_MUTEX_ROBUST yields
// EOWNERDEAD to the next locker, which must mark the mutex consistent
// before unlocking. (The IPC classes use exactly this pattern via
// detail::robust_mutex.hpp; exercising it end-to-end would require
// SIGKILLing a real process, which is not ctest-friendly.)
TEST(RobustMutexTest, OwnerDeathIsRecoverable) {
  const std::string shm_name = "/ihrs_test_robust_" + std::to_string(::getpid());
  const int fd = ::shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  ASSERT_NE(fd, -1);
  ASSERT_EQ(::ftruncate(fd, 4096), 0);

  auto* region = static_cast<std::byte*>(::mmap(nullptr, 4096, PROT_READ | PROT_WRITE,
                                                MAP_SHARED, fd, 0));
  ASSERT_NE(region, MAP_FAILED);
  auto* mutex = new (region) pthread_mutex_t;

  pthread_mutexattr_t attr;
  pthread_mutexattr_init(&attr);
  pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
  pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST);
  ASSERT_EQ(pthread_mutex_init(mutex, &attr), 0);
  pthread_mutexattr_destroy(&attr);

  // Lock and die (thread exit while holding the lock).
  std::thread doomed([&] { ASSERT_EQ(pthread_mutex_lock(mutex), 0); });
  doomed.join();

  // The next lock must report owner death — not hang.
  const int rc = pthread_mutex_lock(mutex);
  EXPECT_EQ(rc, EOWNERDEAD);
  ASSERT_EQ(pthread_mutex_consistent(mutex), 0);
  EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
  EXPECT_EQ(pthread_mutex_lock(mutex), 0); // fully usable again
  EXPECT_EQ(pthread_mutex_unlock(mutex), 0);

  pthread_mutex_destroy(mutex);
  ::munmap(region, 4096);
  ::close(fd);
  ::shm_unlink(shm_name.c_str());
}

namespace {
/// Creates a raw segment the way a crashed/slow creator would leave it.
class RawSegment {
public:
  RawSegment(const std::string& name, off_t size, mode_t mode = 0600) : name_(name) {
    fd_ = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, mode);
    if (fd_ != -1) {
      (void)::fchmod(fd_, mode); // exact mode, independent of the umask
    }
    if (fd_ != -1 && size > 0) {
      (void)::ftruncate(fd_, size); // zero-filled: "initialized" stays false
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

std::string unique_name(const char* tag) {
  return std::string("/ihrs_test_") + tag + "_" + std::to_string(::getpid());
}
} // namespace

static_assert(!std::is_copy_constructible_v<GenericSHMPublisher<Payload>>,
              "SHM endpoints own a mapping: copying would double-unmap");
static_assert(!std::is_copy_constructible_v<GenericSHMSubscriber<Payload>>,
              "SHM endpoints own a mapping: copying would double-unmap");

// Regression: a subscriber attaching to a segment whose creator never
// finished initializing used to spin forever.
TEST(GenericShmTest, AttachToUninitializedSegmentTimesOut) {
  const auto name = unique_name("uninit");
  RawSegment raw(name, 4096);
  ASSERT_TRUE(raw.ok());

  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_THROW(GenericSHMSubscriber<Payload>(name, sizeof(Payload) + 256,
                                             [](const Payload&) {}, 10,
                                             std::chrono::milliseconds(100)),
               std::runtime_error);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::seconds(2));
}

// Regression: attaching between the creator's shm_open() and ftruncate()
// mapped a zero-length file, and the first access raised SIGBUS.
TEST(GenericShmTest, AttachBeforeCreatorSizedSegmentThrows) {
  const auto name = unique_name("unsized");
  RawSegment raw(name, 0);
  ASSERT_TRUE(raw.ok());

  EXPECT_THROW(GenericSHMSubscriber<Payload>(name, sizeof(Payload) + 256,
                                             [](const Payload&) {}, 10,
                                             std::chrono::milliseconds(100)),
               std::runtime_error);
}

// A segment too small for the header + payload must be rejected up front
// instead of writing past the mapping.
TEST(GenericShmTest, RejectsSizeSmallerThanLayout) {
  EXPECT_THROW(GenericSHMPublisher<Payload>(unique_name("small"), 8,
                                            [](int) { return Payload{}; }),
               std::invalid_argument);
}

// Regression: the name was stored as a borrowed const char*, so passing a
// temporary string made shm_unlink() read freed memory at destruction.
TEST(GenericShmTest, PublisherOwnsNameAndUnlinksOnDestruction) {
  const auto name = unique_name("owned");
  {
    GenericSHMPublisher<Payload> pub(std::string(name), sizeof(Payload) + 256,
                                     [](int) { return Payload{}; });
  }
  errno = 0;
  EXPECT_EQ(::shm_open(name.c_str(), O_RDWR, 0666), -1);
  EXPECT_EQ(errno, ENOENT);
}

// Segments are private to the creating user: other local users must not be
// able to read samples or tamper with the shared mutex.
TEST(GenericShmTest, SegmentIsCreatedOwnerOnly) {
  const auto name = unique_name("perm");
  GenericSHMPublisher<Payload> pub(name, sizeof(Payload) + 256, [](int) { return Payload{}; });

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
TEST(GenericShmTest, RefusesSegmentAccessibleByOthers) {
  using ihrs::ipc::detail::ShmSegment;
  const auto tight = unique_name("tight");
  RawSegment ok(tight, 4096, 0600);
  ASSERT_TRUE(ok.ok());
  EXPECT_NO_THROW(ShmSegment(tight, 4096, ShmSegment::Mode::Attach,
                             std::chrono::milliseconds(100)));

  const auto loose = unique_name("loose");
  RawSegment raw(loose, 4096, 0666);
  ASSERT_TRUE(raw.ok());
  EXPECT_THROW(ShmSegment(loose, 4096, ShmSegment::Mode::Attach,
                          std::chrono::milliseconds(100)),
               std::runtime_error);
}

// Peers may size a segment differently (e.g. "+256" vs exact layout): an
// attacher only needs the layout to fit and maps the creator's real size.
TEST(GenericShmTest, AttachesToSegmentSizedDifferentlyByCreator) {
  const auto name = unique_name("sizes");
  GenericSHMPublisher<Payload> pub(name, sizeof(ihrs::ipc::detail::GenericLayout<Payload>),
                                   [](int) { return Payload{7, 1.0}; });
  EXPECT_NO_THROW(GenericSHMSubscriber<Payload>(name, sizeof(Payload) + 4096,
                                                [](const Payload&) {}, 10,
                                                std::chrono::milliseconds(100)));
}
