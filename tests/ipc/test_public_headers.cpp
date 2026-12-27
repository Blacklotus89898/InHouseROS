// Start and NoPublisherError are part of the public API, so they have public headers of their
// own: this file includes nothing else from ihrs::ipc.
#include <ihrs/ipc/errors.hpp>
#include <ihrs/ipc/start.hpp>

#include <gtest/gtest.h>

#include <stdexcept>
#include <type_traits>

TEST(IpcPublicHeaders, StartAndNoPublisherErrorStandAlone) {
    static_assert(std::is_base_of_v<std::runtime_error, ihrs::ipc::NoPublisherError>);
    const ihrs::ipc::Start start = ihrs::ipc::Start::Latest;
    EXPECT_NE(start, ihrs::ipc::Start::Next);
    EXPECT_THROW(throw ihrs::ipc::NoPublisherError("none"), ihrs::ipc::NoPublisherError);
}
