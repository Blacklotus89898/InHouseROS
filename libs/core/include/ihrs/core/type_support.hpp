#pragma once

#include <cstdint>
#include <string_view>

namespace ihrs::core {

/// Compile-time type identity for topic payloads.
///
/// Hashes the compiler-generated function signature that embeds T's mangled
/// name (FNV-1a). Equal for the same type within one binary; different types
/// collide with negligible probability. The guarantee is same-binary only —
/// hashes must not be persisted across ABI boundaries.
template <typename T>
[[nodiscard]] consteval std::uint64_t type_hash() noexcept {
#if defined(_MSC_VER)
    constexpr std::string_view kSignature = __FUNCSIG__;
#else
    constexpr std::string_view kSignature = __PRETTY_FUNCTION__;
#endif
    std::uint64_t hash = 14695981039346656037ull; // FNV-1a offset basis
    for (const char c : kSignature) {
        hash ^= static_cast<std::uint64_t>(static_cast<unsigned char>(c));
        hash *= 1099511628211ull; // FNV-1a prime
    }
    return hash;
}

} // namespace ihrs::core
