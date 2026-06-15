#include "pcie_dma/dma_buffer.h"
#include <cstdlib>
#include <cstring>
#include <sys/mman.h>
#include <unistd.h>

#ifdef USE_HUGEPAGES
#include <sys/mman.h>
#endif

namespace litho {

void DMABufferDeleter::operator()(void* ptr) const noexcept {
    if (ptr) {
        ::free(ptr);
    }
}

bool DMABuffer::allocate(size_t size, bool use_hugepages) noexcept {
    if (ptr_) {
        deallocate();
    }

    size_ = size;
    is_hugepage_ = false;

#ifdef USE_HUGEPAGES
    if (use_hugepages) {
        void* buf = ::mmap(nullptr, size,
                           PROT_READ | PROT_WRITE,
                           MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB,
                           -1, 0);
        if (buf != MAP_FAILED) {
            ptr_ = buf;
            is_hugepage_ = true;
            ::memset(ptr_, 0, size_);
            return true;
        }
    }
#endif

    void* buf = nullptr;
    if (::posix_memalign(&buf, DEFAULT_ALIGNMENT, size) != 0) {
        return false;
    }
    if (!buf) {
        return false;
    }
    ptr_ = buf;
    ::memset(ptr_, 0, size_);
    return true;
}

void DMABuffer::deallocate() noexcept {
    if (!ptr_) return;

#ifdef USE_HUGEPAGES
    if (is_hugepage_) {
        ::munmap(ptr_, size_);
    } else {
        ::free(ptr_);
    }
#else
    ::free(ptr_);
#endif

    ptr_ = nullptr;
    size_ = 0;
    phys_addr_ = 0;
    is_hugepage_ = false;
}

void DMABuffer::prefetch() const noexcept {
    if (!ptr_ || size_ == 0) return;
    volatile const char* p = static_cast<const char*>(ptr_);
    for (size_t i = 0; i < size_; i += 64) {
        (void)p[i];
    }
}

}
