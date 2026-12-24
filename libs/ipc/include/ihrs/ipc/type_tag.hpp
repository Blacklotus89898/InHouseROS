#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>

/// What a reader checks before it reads a ring (see ShmRingSubscriber) or a UDP packet (see
/// ihrs::bridge::UdpTopicSource): the type's name, and the version of its layout.
namespace ihrs::ipc {

/// The compiler's spelling of T, for example "robot::Wheel".
template <typename T>
[[nodiscard]] constexpr std::string_view type_signature() noexcept {
    return __PRETTY_FUNCTION__;
}

/// T's name as written in the source, without anonymous namespaces.
template <typename T>
[[nodiscard]] std::string type_name() {
    // The text around the type is the same for every T, so measure it once.
    constexpr std::string_view kKnown = type_signature<double>();
    constexpr std::size_t kBefore = kKnown.find("double");
    constexpr std::size_t kAfter = kKnown.size() - kBefore - std::string_view("double").size();
    constexpr std::string_view kSignature = type_signature<T>();

    std::string name(kSignature.substr(kBefore, kSignature.size() - kBefore - kAfter));
    for (const std::string_view hidden : {"{anonymous}::", "(anonymous namespace)::"}) {
        for (auto at = name.find(hidden); at != std::string::npos; at = name.find(hidden)) {
            name.erase(at, hidden.size());
        }
    }
    return name;
}

/// `T::kTypeVersion` if T declares one, else 0. Raise it when the layout changes, so readers
/// built with the old one refuse the new one instead of misreading it.
template <typename T>
[[nodiscard]] constexpr std::uint32_t type_version() noexcept {
    if constexpr (requires { T::kTypeVersion; }) {
        return static_cast<std::uint32_t>(T::kTypeVersion);
    } else {
        return 0;
    }
}

/// type_name<T>(), with "@<version>" when type_version<T>() is above 0: "robot::Wheel@2".
template <typename T>
[[nodiscard]] std::string type_tag() {
    constexpr std::uint32_t kVersion = type_version<T>();
    return kVersion == 0 ? type_name<T>() : type_name<T>() + "@" + std::to_string(kVersion);
}

} // namespace ihrs::ipc
