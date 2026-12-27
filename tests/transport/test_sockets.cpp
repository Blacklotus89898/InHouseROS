#include <ihrs/transport/framing.hpp>
#include <ihrs/transport/tcp_receiver.hpp>
#include <ihrs/transport/tcp_sender.hpp>
#include <ihrs/transport/udp_receiver.hpp>
#include <ihrs/transport/udp_sender.hpp>

#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <future>
#include <span>
#include <vector>
#include <string>
#include <thread>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace ihrs::transport;

namespace {

// Receivers bind port 0 and senders read the port back: a fixed port can be taken by another
// program, or picked by the OS as the local port of some outgoing connection (44xxx is inside
// Linux's ephemeral range), which made these tests fail now and then with "bind failed".
constexpr int kAnyPort = 0;

/// Waits for a value with a timeout so a regression cannot hang ctest.
/// The bytes a receiver handed over, as text for comparisons.
std::string text(std::span<const std::byte> bytes) {
  return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

template <typename T>
std::optional<T> wait_for(std::future<T>& f, std::chrono::seconds limit) {
  if (f.wait_for(limit) == std::future_status::ready) {
    return f.get();
  }
  return std::nullopt;
}

} // namespace

TEST(TcpTransportTest, LoopbackDelivery) {
  std::promise<std::string> got;
  auto received = got.get_future();

  TcpReceiver receiver(kAnyPort, [&](std::span<const std::byte> s) { got.set_value(text(s)); });
  std::thread rx([&] { receiver.run(); });

  TcpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
  ASSERT_TRUE(sender.send("hello-tcp"));

  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, "hello-tcp");

  sender.close();
  receiver.stop();
  rx.join();
}

TEST(UdpTransportTest, LoopbackDelivery) {
  std::promise<std::string> got;
  auto received = got.get_future();

  UdpReceiver receiver(kAnyPort, [&](std::span<const std::byte> s) { got.set_value(text(s)); });
  std::thread rx([&] { receiver.run(); });

  UdpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
  ASSERT_TRUE(sender.send("hello-udp"));

  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, "hello-udp");

  sender.close();
  receiver.stop();
  rx.join();
}

TEST(UdpTransportTest, StopUnblocksRunPromptly) {
  UdpReceiver receiver(kAnyPort, [](std::span<const std::byte>) {});

  std::thread rx([&] { receiver.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const auto t0 = std::chrono::steady_clock::now();
  receiver.stop();
  rx.join();
  const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0);

  EXPECT_LT(elapsed.count(), 2.0);
}

TEST(UdpTransportTest, BinaryPayloadSurvivesLoopback) {
  std::promise<std::string> got;
  auto received = got.get_future();

  UdpReceiver receiver(kAnyPort, [&](std::span<const std::byte> s) { got.set_value(text(s)); });
  std::thread rx([&] { receiver.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const std::string binary{char(0x00), char(0x01), char(0xFF), char(0x00), char(0x7F)};
  UdpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
  ASSERT_TRUE(sender.send(std::span(
      reinterpret_cast<const std::byte*>(binary.data()), binary.size())));

  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, binary); // size preserved, embedded NULs intact
  EXPECT_EQ(sender.last_error(), 0);

  sender.close();
  receiver.stop();
  rx.join();
}

TEST(TcpTransportTest, FramedRoundTripOverByteStream) {
  // TCP coalesces/splits segments; framing must hide that from the app.
  std::promise<std::vector<std::string>> got;
  auto received = got.get_future();
  std::vector<std::string> frames_scratch;

  ihrs::transport::framing::FrameExtractor extractor;
  TcpReceiver receiver(kAnyPort, [&](std::span<const std::byte> chunk) {
    extractor.feed(chunk,
                   [&](std::span<const std::byte> frame) {
                     frames_scratch.push_back(
                         std::string(reinterpret_cast<const char*>(frame.data()), frame.size()));
                     if (frames_scratch.size() == 3) {
                       got.set_value(frames_scratch);
                     }
                   });
  });
  std::thread rx([&] { receiver.run(); });

  TcpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));

  const std::string msg1{"frame-one"};
  const std::string msg2{char(0x00), char(0xAB), char(0x00)}; // binary, with NULs
  const std::string msg3{"three"};

  // Send back-to-back (likely coalesced into one segment)...
  ASSERT_TRUE(sender.send_framed(std::span(
      reinterpret_cast<const std::byte*>(msg1.data()), msg1.size())));
  ASSERT_TRUE(sender.send_framed(std::span(
      reinterpret_cast<const std::byte*>(msg2.data()), msg2.size())));
  ASSERT_TRUE(sender.send_framed(std::span(
      reinterpret_cast<const std::byte*>(msg3.data()), msg3.size())));

  // ...the extractor must still deliver exactly the three frames, in order.
  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->size(), 3u);
  EXPECT_EQ((*result)[0], msg1);
  EXPECT_EQ((*result)[1], msg2);
  EXPECT_EQ((*result)[2], msg3);

  sender.close();
  receiver.stop();
  rx.join();
}

namespace {
std::size_t open_fd_count() {
  std::size_t n = 0;
  for ([[maybe_unused]] const auto& e : std::filesystem::directory_iterator("/proc/self/fd")) {
    ++n;
  }
  return n;
}
} // namespace

// Regression: writing to a peer that went away must fail with an error,
// not kill the whole process with SIGPIPE.
TEST(TcpTransportTest, SendToClosedPeerFailsWithoutSigpipe) {
  TcpSender sender;
  {
    TcpReceiver receiver(kAnyPort, [](std::span<const std::byte>) {});
    std::thread rx([&] { receiver.run(); });
    ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    receiver.stop();
    rx.join();
  } // receiver destroyed: peer socket closed

  const std::vector<std::byte> chunk(64 * 1024, std::byte{0x5A});
  bool failed = false;
  for (int i = 0; i < 200 && !failed; ++i) {
    failed = !sender.send(std::span<const std::byte>(chunk));
  }
  EXPECT_TRUE(failed);
  EXPECT_NE(sender.last_error(), 0);
}

// Regression: a failed connect() must not leak its socket, and connecting
// again must not leak the previous one.
TEST(TcpTransportTest, RepeatedConnectDoesNotLeakSockets) {
  // A bound socket that never listens holds a port on which every connect is refused.
  const int holder = ::socket(AF_INET, SOCK_STREAM, 0);
  ASSERT_GE(holder, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t len = sizeof(addr);
  ASSERT_EQ(::bind(holder, reinterpret_cast<sockaddr*>(&addr), len), 0);
  ASSERT_EQ(::getsockname(holder, reinterpret_cast<sockaddr*>(&addr), &len), 0);
  const int port = ntohs(addr.sin_port);

  TcpSender sender;
  const std::size_t before = open_fd_count();
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(sender.connect("127.0.0.1", port)); // nobody listening
  }
  EXPECT_EQ(open_fd_count(), before);
  ::close(holder);
}

// Asked for port 0, a receiver binds a free port chosen by the OS and reports it.
TEST(TransportTest, ReceiversOnPortZeroReportTheChosenPort) {
  const TcpReceiver tcp(kAnyPort, [](std::span<const std::byte>) {});
  const UdpReceiver udp(kAnyPort, [](std::span<const std::byte>) {});
  EXPECT_GT(tcp.port(), 0);
  EXPECT_GT(udp.port(), 0);
}

// Regression: an unparsable address must be rejected, not silently turned
// into 0.0.0.0 (which Linux routes to localhost).
TEST(TcpTransportTest, ConnectRejectsInvalidAddress) {
  TcpReceiver receiver(kAnyPort, [](std::span<const std::byte>) {});
  std::thread rx([&] { receiver.run(); });

  TcpSender sender;
  EXPECT_FALSE(sender.connect("not-an-ip", 9));

  receiver.stop();
  rx.join();
}

// Regression: datagrams larger than the old 1 KiB buffer must arrive whole.
TEST(UdpTransportTest, LargeDatagramArrivesIntact) {
  std::promise<std::string> got;
  auto received = got.get_future();

  UdpReceiver receiver(kAnyPort, [&](std::span<const std::byte> s) { got.set_value(text(s)); });
  std::thread rx([&] { receiver.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  std::string big(8000, 'x');
  big[4000] = '\0';
  UdpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
  ASSERT_TRUE(sender.send(std::span(reinterpret_cast<const std::byte*>(big.data()), big.size())));

  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, big);

  sender.close();
  receiver.stop();
  rx.join();
}

// UdpSender must reject unparsable addresses too.
TEST(UdpTransportTest, ConnectRejectsInvalidAddress) {
  UdpSender sender;
  EXPECT_FALSE(sender.connect("not-an-ip", 9));
}

TEST(UdpTransportTest, EmptyDatagramGivesEmptySpan) {
  std::promise<std::size_t> got;
  auto received = got.get_future();

  UdpReceiver receiver(kAnyPort, [&](std::span<const std::byte> s) { got.set_value(s.size()); });
  std::thread rx([&] { receiver.run(); });

  UdpSender sender;
  ASSERT_TRUE(sender.connect("127.0.0.1", receiver.port()));
  ASSERT_TRUE(sender.send(std::span<const std::byte>{}));

  const auto result = wait_for(received, std::chrono::seconds(5));
  ASSERT_TRUE(result.has_value()) << "an empty datagram is a message too";
  EXPECT_EQ(*result, 0u);

  sender.close();
  receiver.stop();
  rx.join();
}
