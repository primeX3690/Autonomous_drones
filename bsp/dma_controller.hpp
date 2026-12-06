


#ifndef DMA_CONTROLLER_HPP
#define DMA_CONTROLLER_HPP

#include <cstdint>

namespace DMAController {
    void init();
    void transfer_radar_buffer(const uint32_t* source, uint32_t* destination, uint32_t size_bytes);
    bool is_transfer_complete();
}

#endif // DMA_CONTROLLER_HPP