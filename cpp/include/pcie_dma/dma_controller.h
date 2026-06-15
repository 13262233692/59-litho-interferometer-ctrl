#ifndef PCIE_DMA_DMA_CONTROLLER_H
#define PCIE_DMA_DMA_CONTROLLER_H

#include "pcie_dma/dma_buffer.h"
#include <cstdint>
#include <functional>
#include <atomic>
#include <string>

namespace litho {

struct PCIeDeviceConfig {
    uint16_t vendor_id = 0x10EE;
    uint16_t device_id = 0x903F;
    int bar_index = 0;
    size_t bar_size = 16 * 1024 * 1024;
    size_t dma_ring_count = 4096;
    size_t dma_buffer_size = 32 * 1024 * 1024;
    bool use_hugepages = true;
};

struct DMADescriptor {
    uint64_t src_addr;
    uint64_t dst_addr;
    uint32_t length;
    uint32_t status;
    uint64_t timestamp_ns;
};

class DMAController {
public:
    using FrameCallback = std::function<void(const void* data, size_t len, uint64_t timestamp_ns)>;

    DMAController() = default;
    ~DMAController();

    DMAController(const DMAController&) = delete;
    DMAController& operator=(const DMAController&) = delete;

    bool initialize(const PCIeDeviceConfig& cfg) noexcept;
    void shutdown() noexcept;

    bool start_dma() noexcept;
    bool stop_dma() noexcept;

    bool read_register(uint32_t offset, uint32_t& value) noexcept;
    bool write_register(uint32_t offset, uint32_t value) noexcept;

    void* bar_ptr() const noexcept { return bar_ptr_; }
    int dev_fd() const noexcept { return dev_fd_; }

    DMABuffer& rx_buffer() noexcept { return rx_buffer_; }
    const DMABuffer& rx_buffer() const noexcept { return rx_buffer_; }

    bool is_running() const noexcept { return running_.load(std::memory_order_acquire); }

private:
    bool map_bar() noexcept;
    void unmap_bar() noexcept;
    bool configure_dma_engine() noexcept;
    bool enable_dma_interrupts() noexcept;
    bool disable_dma_interrupts() noexcept;

    int dev_fd_ = -1;
    void* bar_ptr_ = nullptr;
    size_t bar_mapped_size_ = 0;
    DMABuffer rx_buffer_;
    PCIeDeviceConfig config_;
    std::atomic<bool> running_{false};
    std::atomic<uint32_t> dma_seq_{0};

    static constexpr uint32_t REG_DMA_CTRL = 0x0000;
    static constexpr uint32_t REG_DMA_STATUS = 0x0004;
    static constexpr uint32_t REG_DMA_SRC_LO = 0x0008;
    static constexpr uint32_t REG_DMA_SRC_HI = 0x000C;
    static constexpr uint32_t REG_DMA_DST_LO = 0x0010;
    static constexpr uint32_t REG_DMA_DST_HI = 0x0014;
    static constexpr uint32_t REG_DMA_LEN = 0x0018;
    static constexpr uint32_t REG_DMA_DESC_COUNT = 0x001C;
    static constexpr uint32_t REG_INT_CTRL = 0x0020;
    static constexpr uint32_t REG_INT_STATUS = 0x0024;

    static constexpr uint32_t DMA_CTRL_START = 0x1;
    static constexpr uint32_t DMA_CTRL_STOP = 0x2;
    static constexpr uint32_t DMA_CTRL_RESET = 0x4;
    static constexpr uint32_t DMA_CTRL_INT_EN = 0x8;
    static constexpr uint32_t DMA_STATUS_IDLE = 0x0;
    static constexpr uint32_t DMA_STATUS_RUNNING = 0x1;
    static constexpr uint32_t DMA_STATUS_ERROR = 0x2;
};

}
#endif
