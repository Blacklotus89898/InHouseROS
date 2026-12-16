#include "ihrs/ipc/detail/shm_segment.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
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
                       std::chrono::milliseconds timeout, std::size_t min_attach_size)
    : name_(std::move(name)), size_(size) {
    if (size_ == 0) {
        throw std::invalid_argument("shared memory segment size must be > 0");
    }

    if (mode == Mode::CreateOrAttach) {
        // Owner-only: other local users must not read samples or corrupt
        // the process-shared mutex.
        fd_ = ::shm_open(name_.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd_ >= 0) {
            is_creator_ = true;
            if (::ftruncate(fd_, static_cast<off_t>(size_)) != 0) {
                const auto err = sys_error("ftruncate failed for", name_);
                release();
                throw err;
            }
        } else if (errno != EEXIST) {
            throw sys_error("shm_open (create) failed for", name_);
        }
    }
    if (fd_ < 0) {
        fd_ = ::shm_open(name_.c_str(), O_RDWR, 0);
        if (fd_ < 0) {
            throw sys_error("shm_open failed for", name_);
        }
        // Refuse a segment another user created (or squatted) under our name:
        // we would otherwise lock a mutex living in memory they control.
        struct stat owner {};
        if (::fstat(fd_, &owner) != 0 || owner.st_uid != ::geteuid()) {
            release();
            throw std::runtime_error("shared memory segment '" + name_ +
                                     "' is owned by another user; refusing to attach");
        }
        // Group/other access (e.g. a stale 0666 segment from an older build)
        // means another user may already have it mapped: refuse, don't chmod.
        if ((owner.st_mode & 077) != 0) {
            release();
            throw std::runtime_error("shared memory segment '" + name_ +
                                     "' is accessible by other users; unlink it and retry");
        }
        // The creator may not have called ftruncate() yet: wait for it,
        // then map whatever size it chose.
        const std::size_t needed = min_attach_size != 0 ? min_attach_size : size_;
        const bool sized = wait_until(
            [this, needed] {
                struct stat st {};
                if (::fstat(fd_, &st) != 0 || static_cast<std::size_t>(st.st_size) < needed) {
                    return false;
                }
                size_ = static_cast<std::size_t>(st.st_size);
                return true;
            },
            timeout);
        if (!sized) {
            release();
            throw std::runtime_error("shared memory segment '" + name_ +
                                     "' is smaller than expected (size mismatch, or its "
                                     "creator never sized it)");
        }
    }

    ptr_ = ::mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (ptr_ == MAP_FAILED) {
        ptr_ = nullptr;
        const auto err = sys_error("mmap failed for", name_);
        release();
        throw err;
    }
}

ShmSegment::~ShmSegment() { release(); }

void ShmSegment::release() noexcept {
    if (ptr_ != nullptr) {
        ::munmap(ptr_, size_);
        ptr_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    if (is_creator_) {
        ::shm_unlink(name_.c_str()); // failure is fine: already gone
        is_creator_ = false;
    }
}

} // namespace ihrs::ipc::detail
