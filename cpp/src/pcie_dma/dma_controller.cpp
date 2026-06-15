#include "pcie_dma/dma_controller.h"
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <cstring>
#include <cstdio>

namespace litho {

DMAController::~DMAController() {
    shutdown();
}

bool DMAController::initialize(const PCIeDeviceConfig& cfg) noexcept {
    config_ = cfg;

    char dev_path[64];
    ::snprintf(dev_path, sizeof(dev_path), "/dev/xdma%d_h2c_0", 0);

    dev_fd_ = ::open(dev_path, O_RDWR | O_NONBLOCK);
    if (dev_fd_ < 0) {
        ::snprintf(dev_path, sizeof(dev_path), "/dev/fpga_pcie_bar%d", config_.bar_index);
        dev_fd_ = ::open(dev_path, O_RDWR | O_SYNC);
        if (dev_fd_ < 0) {
            return false;
        }
    }

    if (!map_bar()) {
        ::close(dev_fd_);
        dev_fd_ = -1;
        return false;
    }

    if (!rx_buffer_.allocate(config_.dma_buffer_size, config_.use_hugepages)) {
        unmap_bar();
        ::close(dev_fd_);
        dev_fd_ = -1;
        return false;
    }

    rx_buffer_.prefetch();

    if (!configure_dma_engine()) {
        rx_buffer_.deallocate();
        unmap_bar();
        ::close(dev_fd_);
        dev_fd_ = -1;
        return false;
    }

    return true;
}

void DMAController::shutdown() noexcept {
    stop_dma();
    if (bar_ptr_) {
        unmap_bar();
    }
    if (dev_fd_ >= 0) {
        ::close(dev_fd_);
        dev_fd_ = -1;
    }
    rx_buffer_.deallocate();
}

bool DMAController::start_dma() noexcept {
    if (running_.load(std::memory_order_acquire)) return true;

    if (!enable_dma_interrupts()) return false;

    if (!write_register(REG_DMA_SRC_LO, static_cast<uint32_t>(rx_buffer_.physical_addr() & 0xFFFFFFFF))) return false;
    if (!write_register(REG_DMA_SRC_HI, static_cast<uint32_t>(rx_buffer_.physical_addr() >> 32))) return false;
    if (!write_register(REG_DMA_DST_LO, static_cast<uint32_t>(0))) return false;
    if (!write_register(REG_DMA_DST_HI, static_cast<uint32_t>(0))) return false;
    if (!write_register(REG_DMA_LEN, static_cast<uint32_t>(config_.dma_buffer_size))) return false;
    if (!write_register(REG_DMA_DESC_COUNT, static_cast<uint32_t>(config_.dma_ring_count))) return false;

    if (!write_register(REG_DMA_CTRL, DMA_CTRL_START)) return false;

    running_.store(true, std::memory_order_release);
    return true;
}

bool DMAController::stop_dma() noexcept {
    if (!running_.load(std::memory_order_acquire)) return true;

    write_register(REG_DMA_CTRL, DMA_CTRL_STOP);
    disable_dma_interrupts();

    running_.store(false, std::memory_order_release);
    return true;
}

bool DMAController::read_register(uint32_t offset, uint32_t& value) noexcept {
    if (!bar_ptr_ || offset + sizeof(uint32_t) > bar_mapped_size_) return false;
    value = *reinterpret_cast<volatile uint32_t*>(static_cast<char*>(bar_ptr_) + offset);
    return true;
}

bool DMAController::write_register(uint32_t offset, uint32_t value) noexcept {
    if (!bar_ptr_ || offset + sizeof(uint32_t) > bar_mapped_size_) return false;
    *reinterpret_cast<volatile uint32_t*>(static_cast<char*>(bar_ptr_) + offset) = value;
    return true;
}

bool DMAController::map_bar() noexcept {
    if (dev_fd_ < 0) return false;

    bar_ptr_ = ::mmap(nullptr, config_.bar_size,
                      PROT_READ | PROT_WRITE,
                      MAP_SHARED, dev_fd_, 0);

    if (bar_ptr_ == MAP_FAILED) {
        bar_ptr_ = nullptr;
        return false;
    }

    bar_mapped_size_ = config_.bar_size;
    return true;
}

void DMAController::unmap_bar() noexcept {
    if (bar_ptr_) {
        ::munmap(bar_ptr_, bar_mapped_size_);
        bar_ptr_ = nullptr;
        bar_mapped_size_ = 0;
    }
}

bool DMAController::configure_dma_engine() noexcept {
    write_register(REG_DMA_CTRL, DMA_CTRL_RESET);

    uint32_t status = 0;
    for (int i = 0; i < 1000; ++i) {
        if (read_register(REG_DMA_STATUS, status) && status == DMA_STATUS_IDLE) {
            return true;
        }
    }
    return false;
}

bool DMAController::enable_dma_interrupts() noexcept {
    return write_register(REG_INT_CTRL, DMA_CTRL_INT_EN);
}

bool DMAController::disable_dma_interrupts() noexcept {
    return write_register(REG_INT_CTRL, 0x0);
}

}
