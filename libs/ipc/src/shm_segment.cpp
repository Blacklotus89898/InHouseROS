#include "ihrs/ipc/detail/shm_segment.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace ihrs::ipc::detail {

namespace {

std::runtime_error sys_error(const std::string& what, const std::string& name) {
    return std::runtime_error(what + " '" + name + "': " + std::strerror(errno));
}

} // namespace

bool wait_until(const std::function<bool()>& ready, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!ready()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

ShmSegment::ShmSegment(std::string name, std::size_t size, Mode mode,
                       std::chrono::milliseconds timeout)
    : name_(std::move(name)), size_(size) {
    if (size_ == 0) {
        throw std::invalid_argument("shared memory segment size must be > 0");
    }

    if (mode == Mode::CreateExclusive) {
        create_exclusive();
    } else {
        fd_ = ::shm_open(name_.c_str(), O_RDONLY, 0);
        if (fd_ < 0) {
            const bool missing = errno == ENOENT;
            const auto err = sys_error("shm_open failed for", name_);
            if (missing) {
                throw NoPublisherError(err.what());
            }
            throw err;
        }
        check_private();
        // The creator may not have called ftruncate() yet: wait for it,
        // then map whatever size it chose.
        const std::size_t needed = size_;
        std::size_t seen = 0; // the size the last check saw
        const bool sized = wait_until(
            [this, needed, &seen] {
                struct stat st {};
                seen = ::fstat(fd_, &st) == 0 ? static_cast<std::size_t>(st.st_size) : 0;
                if (seen < needed) {
                    return false;
                }
                size_ = seen;
                return true;
            },
            timeout);
        if (!sized) {
            // Judge by what the check saw, not by a second look: the creator may size the
            // segment in between, and a creator that has not sized it yet is not there yet.
            const bool no_publisher = seen == 0 || !creator_alive();
            release();
            const std::string what = "shared memory segment '" + name_ +
                                     "' is smaller than expected (size mismatch, or its "
                                     "creator never sized it)";
            if (no_publisher) {
                throw NoPublisherError(what);
            }
            throw std::runtime_error(what);
        }
    }

    const int prot = mode == Mode::AttachReadOnly ? PROT_READ : PROT_READ | PROT_WRITE;
    ptr_ = ::mmap(nullptr, size_, prot, MAP_SHARED, fd_, 0);
    if (ptr_ == MAP_FAILED) {
        ptr_ = nullptr;
        const auto err = sys_error("mmap failed for", name_);
        release();
        throw err;
    }
}

ShmSegment::~ShmSegment() { release(); }

void ShmSegment::create_exclusive() {
    bool created = false;
    // Retries cover short races: a peer creating, replacing or removing the
    // segment, or a subscriber briefly holding the lock in creator_alive().
    wait_until(
        [&] {
            // Owner-only: other local users must not read or change samples.
            fd_ = ::shm_open(name_.c_str(), O_CREAT | O_RDWR, 0600);
            if (fd_ < 0) {
                throw sys_error("shm_open (create) failed for", name_);
            }
            check_private();
            struct stat st {};
            if (::flock(fd_, LOCK_EX | LOCK_NB) == 0 && ::fstat(fd_, &st) == 0 &&
                st.st_nlink > 0) { // else: in use, or unlinked since we opened it
                if (st.st_size == 0) {
                    created = true;
                    return true;
                }
                // Its creator is dead. Start from a fresh segment: subscribers
                // may still have the old one mapped.
                ::shm_unlink(name_.c_str());
            }
            ::close(fd_);
            fd_ = -1;
            return false;
        },
        std::chrono::milliseconds(100));
    if (!created) {
        throw std::runtime_error("shared memory segment '" + name_ +
                                 "' already has a live publisher");
    }
    is_creator_ = true;
    resize_new();
}

void ShmSegment::resize_new() {
    if (::ftruncate(fd_, static_cast<off_t>(size_)) != 0) {
        const auto err = sys_error("ftruncate failed for", name_);
        release();
        throw err;
    }
}

void ShmSegment::check_private() {
    // Refuse a segment another user created (or squatted) under our name:
    // we would otherwise trust memory they control.
    struct stat st {};
    if (::fstat(fd_, &st) != 0 || st.st_uid != ::geteuid()) {
        release();
        throw std::runtime_error("shared memory segment '" + name_ +
                                 "' is owned by another user; refusing to attach");
    }
    // Group/other access (e.g. a stale 0666 segment from an older build)
    // means another user may already have it mapped: refuse, don't chmod.
    if ((st.st_mode & 077) != 0) {
        release();
        throw std::runtime_error("shared memory segment '" + name_ +
                                 "' is accessible by other users; unlink it and retry");
    }
}

bool ShmSegment::creator_alive() const noexcept {
    if (::flock(fd_, LOCK_SH | LOCK_NB) != 0) {
        return true; // still locked by the creator
    }
    ::flock(fd_, LOCK_UN);
    return false;
}

void ShmSegment::release() noexcept {
    // Unlink before close: closing drops the lock, after which a new creator
    // may own the name.
    if (is_creator_) {
        ::shm_unlink(name_.c_str()); // failure is fine: already gone
        is_creator_ = false;
    }
    if (ptr_ != nullptr) {
        ::munmap(ptr_, size_);
        ptr_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

} // namespace ihrs::ipc::detail
