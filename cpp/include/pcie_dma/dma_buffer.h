#ifndef PCIE_DMA_DMA_BUFFER_H
#define PCIE_DMA_DMA_DMA_BUFFER_H

#include <cstddef>
#include <cstdint>
#include <memory>

#ifdef USE_HUGEPAGES
#include <sys/mman.h>
#endif

namespace litho {

struct DMABufferDeleter {
    void operator()(void* ptr) const noexcept;
};

using DMABufferPtr = std::unique_ptr<void, DMABufferDeleter>;

class DMABuffer {
public:
    static constexpr size_t DEFAULT_ALIGNMENT = 4096;
    static constexpr size_t HUGEPAGE_SIZE = 2 * 1024 * 1024;

    DMABuffer() noexcept = default;
    ~DMABuffer() = default;

    DMABuffer(DMABuffer&&) noexcept = default;
    DMABuffer& operator=(DMABuffer&&) noexcept = default;

    DMABuffer(const DMABuffer&) = delete;
    DMABuffer& operator=(const DMABuffer&) = delete;

    bool allocate(size_t size, bool use_hugepages = true) noexcept;
    void deallocate() noexcept;

    void* data() const noexcept { return ptr_; }
    size_t size() const noexcept { return size_; }
    bool is_valid() const noexcept { return ptr_ != nullptr; }

    uint64_t physical_addr() const noexcept { return phys_addr_; }

    void prefetch() const noexcept;

private:
    void* ptr_ = nullptr;
    size_t size_ = 0;
    uint64_t phys_addr_ = 0;
    bool is_hugepage_ = false;
};

}
#endif
